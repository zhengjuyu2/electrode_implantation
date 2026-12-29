#include <stddef.h>
#include "main.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "bsp_port.h"

#define CAN_RX_QUEUE_SIZE 16u

static volatile bsp_can_frame_t s_queue[CAN_RX_QUEUE_SIZE];
static volatile uint32_t s_head;
static volatile uint32_t s_tail;
static volatile uint32_t s_dropped;
static volatile uint32_t s_overruns;
static volatile uint32_t s_filter_id;
static volatile uint32_t s_filter_mask;
static uint8_t s_started;

int bsp_can_set_filter(uint32_t id, uint32_t mask)
{
    uint32_t primask;
    if (id > 0x7FFu || mask > 0x7FFu) {
        return BSP_EINVAL;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    s_filter_id = id;
    s_filter_mask = mask;
    __set_PRIMASK(primask);
    return BSP_OK;
}

int bsp_can_init(uint32_t bitrate)
{
    uint32_t clock_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    uint32_t divisor = hfdcan1.Init.NominalPrescaler *
        (1u + hfdcan1.Init.NominalTimeSeg1 + hfdcan1.Init.NominalTimeSeg2);

    if (hfdcan1.Instance != FDCAN1 || divisor == 0u ||
        hfdcan1.Init.ClockDivider != FDCAN_CLOCK_DIV1 ||
        hfdcan1.Init.FrameFormat != FDCAN_FRAME_CLASSIC ||
        (bitrate != 0u && clock_hz / divisor != bitrate)) {
        return BSP_EINVAL;
    }
    if (s_started) {
        return BSP_OK;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0,
            FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_GROUP_RX_FIFO0,
            FDCAN_INTERRUPT_LINE0) != HAL_OK ||
        HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0,
            FDCAN_RX_FIFO_BLOCKING) != HAL_OK) {
        return BSP_EBUS;
    }
    s_head = 0u;
    s_tail = 0u;
    s_dropped = 0u;
    s_overruns = 0u;
    s_filter_id = 0u;
    s_filter_mask = 0u;
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        return BSP_EBUS;
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_LIST_RX_FIFO0, 0u) != HAL_OK) {
        (void)HAL_FDCAN_Stop(&hfdcan1);
        return BSP_EBUS;
    }
    s_started = 1u;
    return BSP_OK;
}

int bsp_can_send(const bsp_can_frame_t *frame, uint32_t timeout_ms)
{
    FDCAN_TxHeaderTypeDef header = {0};
    FDCAN_ProtocolStatusTypeDef protocol;
    uint32_t started_ms = bsp_port_millis();
    if (frame == NULL || frame->dlc > 8u || frame->id > 0x7FFu) {
        return BSP_EINVAL;
    }
    if (frame->is_ext) {
        return BSP_ENOTSUP;
    }
    if (!s_started) {
        return BSP_ENODEV;
    }
    if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol) != HAL_OK || protocol.BusOff) {
        return BSP_EBUS;
    }
    while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0u) {
        if (timeout_ms == 0u) {
            return BSP_EBUSY;
        }
        if ((uint32_t)(bsp_port_millis() - started_ms) >= timeout_ms) {
            return BSP_ETIMEOUT;
        }
    }
    header.Identifier = frame->id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = frame->dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, frame->data) == HAL_OK
        ? BSP_OK : BSP_EBUS;
}

int bsp_can_recv(bsp_can_frame_t *frame, uint32_t timeout_ms)
{
    uint32_t started_ms = bsp_port_millis();
    uint32_t tail;
    uint8_t index;
    volatile const bsp_can_frame_t *slot;
    if (frame == NULL) {
        return BSP_EINVAL;
    }
    if (!s_started) {
        return BSP_ENODEV;
    }
    for (;;) {
        tail = s_tail;
        if (tail != s_head) {
            __DMB();
            slot = &s_queue[tail % CAN_RX_QUEUE_SIZE];
            frame->id = slot->id;
            frame->dlc = slot->dlc;
            frame->is_ext = slot->is_ext;
            for (index = 0u; index < 8u; index++) {
                frame->data[index] = slot->data[index];
            }
            __DMB();
            s_tail = tail + 1u;
            return BSP_OK;
        }
        if (timeout_ms == 0u ||
            (uint32_t)(bsp_port_millis() - started_ms) >= timeout_ms) {
            return BSP_ETIMEOUT;
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t notifications)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];
    uint32_t pending;
    uint32_t head;
    uint8_t index;
    volatile bsp_can_frame_t *slot;
    if (handle != &hfdcan1) {
        return;
    }
    if (notifications & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) {
        s_overruns++;
    }
    pending = HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0);
    if (pending > 3u) {
        pending = 3u;
    }
    while (pending > 0u) {
        pending--;
        if (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
            break;
        }
        if (header.IdType != FDCAN_STANDARD_ID ||
            header.RxFrameType != FDCAN_DATA_FRAME ||
            header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength > 8u ||
            ((header.Identifier ^ s_filter_id) & s_filter_mask) != 0u) {
            continue;
        }
        head = s_head;
        if ((uint32_t)(head - s_tail) >= CAN_RX_QUEUE_SIZE) {
            s_dropped++;
            continue;
        }
        __DMB();
        slot = &s_queue[head % CAN_RX_QUEUE_SIZE];
        slot->id = header.Identifier;
        slot->dlc = (uint8_t)header.DataLength;
        slot->is_ext = 0u;
        for (index = 0u; index < 8u; index++) {
            slot->data[index] = index < slot->dlc ? data[index] : 0u;
        }
        __DMB();
        s_head = head + 1u;
    }
}

uint32_t bsp_can_rx_dropped(void)
{
    return s_dropped;
}

uint32_t bsp_can_rx_overruns(void)
{
    return s_overruns;
}

int bsp_can_busoff_clear(void)
{
    if (!s_started || HAL_FDCAN_Stop(&hfdcan1) != HAL_OK) {
        return BSP_EBUS;
    }
    s_started = 0u;
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        return BSP_EBUS;
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_LIST_RX_FIFO0, 0u) != HAL_OK) {
        (void)HAL_FDCAN_Stop(&hfdcan1);
        return BSP_EBUS;
    }
    s_started = 1u;
    return BSP_OK;
}
