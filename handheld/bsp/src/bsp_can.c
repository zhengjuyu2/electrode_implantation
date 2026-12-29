/**
 * @file    bsp_can.c
 * @brief   FDCAN1 经典 CAN 收发（PA11 = RX，PA12 = TX，SIT3051 收发器，500 kbit/s）。
 *
 * 位时序由 CubeMX 定好：FDCAN 内核时钟 = PCLK1 = 144 MHz，
 *   Prescaler 18 × (1 + Seg1 13 + Seg2 2) = 288 → 144 MHz / 288 = 500 kbit/s，采样点 87.5%。
 * 本模块不再改时序，只在 init 时核对实际波特率与调用方要求是否一致。
 *
 * 本模块只做收发与过滤，不解释报文内容（`Q1` 的 DBC 尚未冻结）。
 * CubeMX 只分配了 1 条标准帧过滤器、0 条扩展帧过滤器，因此：
 *   - 标准帧：一条 mask 过滤器，默认 mask = 0 即全接收；
 *   - 扩展帧：未分配过滤器，`is_ext = 1` 时返回 BSP_ENOTSUP。
 */
#include "main.h"
#include "fdcan.h"
#include "bsp_err.h"
#include "bsp_port.h"
#include "bsp_can.h"

#define CAN_FIFO          FDCAN_RX_FIFO0
#define CAN_STD_FILTER    0u
#define CAN_RX_QUEUE_SIZE 16u

static int s_started = 0;
static volatile bsp_can_frame_t s_rx_queue[CAN_RX_QUEUE_SIZE];
static volatile uint32_t s_rx_head;
static volatile uint32_t s_rx_tail;
static volatile uint32_t s_rx_dropped;
static volatile uint32_t s_rx_overruns;

static void rx_queue_reset(void)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_rx_dropped = 0u;
    s_rx_overruns = 0u;
}

static int rx_queue_pop(bsp_can_frame_t *f)
{
    uint32_t tail = s_rx_tail;
    uint32_t head = s_rx_head;
    volatile const bsp_can_frame_t *slot;
    uint8_t i;

    if (tail == head) {
        return BSP_ETIMEOUT;
    }

    __DMB();
    slot = &s_rx_queue[tail % CAN_RX_QUEUE_SIZE];
    f->id = slot->id;
    f->dlc = slot->dlc;
    f->is_ext = slot->is_ext;
    for (i = 0u; i < 8u; i++) {
        f->data[i] = slot->data[i];
    }
    __DMB();
    s_rx_tail = tail + 1u;
    return BSP_OK;
}

/* PCLK1 / (Prescaler × (1 + Seg1 + Seg2)) */
static uint32_t can_actual_bitrate(void)
{
    uint32_t clk = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    uint32_t div = (uint32_t)hfdcan1.Init.NominalPrescaler *
                   (1u + hfdcan1.Init.NominalTimeSeg1 + hfdcan1.Init.NominalTimeSeg2);

    if (div == 0u) {
        return 0u;
    }
    return clk / div;
}

int bsp_can_set_filter(uint32_t id, uint32_t mask)
{
    FDCAN_FilterTypeDef f;

    f.IdType       = FDCAN_STANDARD_ID;
    f.FilterIndex  = CAN_STD_FILTER;
    f.FilterType   = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = id;
    f.FilterID2    = mask;

    return (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) == HAL_OK) ? BSP_OK : BSP_EBUS;
}

int bsp_can_init(uint32_t bitrate)
{
    int rc;

    if (bitrate != 0u && can_actual_bitrate() != bitrate) {
        return BSP_EINVAL;
    }
    if (s_started) {
        return BSP_OK;
    }

    /* 不匹配的帧直接丢弃（过滤器说了算）；远程帧不接收 */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        return BSP_EBUS;
    }

    rc = bsp_can_set_filter(0u, 0u);
    if (rc != BSP_OK) {
        return rc;
    }

    if (HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_GROUP_RX_FIFO0,
                                       FDCAN_INTERRUPT_LINE0) != HAL_OK ||
        HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, CAN_FIFO,
                                        FDCAN_RX_FIFO_BLOCKING) != HAL_OK ||
        HAL_FDCAN_DeactivateNotification(&hfdcan1,
                                         FDCAN_IT_LIST_RX_FIFO0) != HAL_OK) {
        return BSP_EBUS;
    }

    rx_queue_reset();

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        return BSP_EBUS;
    }

    if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                       FDCAN_IT_LIST_RX_FIFO0,
                                       0u) != HAL_OK) {
        (void)HAL_FDCAN_Stop(&hfdcan1);
        return BSP_EBUS;
    }

    s_started = 1;
    return BSP_OK;
}

int bsp_can_send(const bsp_can_frame_t *f, uint32_t timeout_ms)
{
    FDCAN_TxHeaderTypeDef hdr;
    uint32_t free_before;
    uint32_t deadline;

    if (f == NULL || f->dlc > 8u) {
        return BSP_EINVAL;
    }
    if (f->is_ext != 0u) {
        return BSP_ENOTSUP;
    }
    if (!s_started) {
        return BSP_EBUS;
    }

    hdr.Identifier          = f->id;
    hdr.IdType              = FDCAN_STANDARD_ID;
    hdr.TxFrameType         = FDCAN_DATA_FRAME;
    hdr.DataLength          = (uint32_t)f->dlc;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0u;

    free_before = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, (uint8_t *)f->data) != HAL_OK) {
        return BSP_EBUS;    /* 发送 FIFO 满 */
    }

    if (timeout_ms == 0u) {
        return BSP_OK;
    }

    /* AutoRetransmission = DISABLE，所以只能等这一帧真发出去或超时 */
    deadline = bsp_port_millis() + timeout_ms;
    while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < free_before) {
        if ((int32_t)(bsp_port_millis() - deadline) >= 0) {
            return BSP_ETIMEOUT;
        }
    }

    return BSP_OK;
}

int bsp_can_recv(bsp_can_frame_t *f, uint32_t timeout_ms)
{
    uint32_t deadline;

    if (f == NULL) {
        return BSP_EINVAL;
    }
    if (!s_started) {
        return BSP_EBUS;
    }

    deadline = bsp_port_millis() + timeout_ms;

    for (;;) {
        if (rx_queue_pop(f) == BSP_OK) {
            return BSP_OK;
        }
        if (timeout_ms == 0u) {
            return BSP_ETIMEOUT;
        }
        if ((int32_t)(bsp_port_millis() - deadline) >= 0) {
            break;
        }
    }

    return BSP_ETIMEOUT;
}

uint32_t bsp_can_rx_dropped(void)
{
    return s_rx_dropped;
}

uint32_t bsp_can_rx_overruns(void)
{
    return s_rx_overruns;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t data[64] = {0};
    uint32_t pending;

    if (hfdcan != &hfdcan1) {
        return;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u) {
        s_rx_overruns++;
    }

    pending = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, CAN_FIFO);
    while (pending > 0u) {
        uint32_t head;
        uint32_t tail;
        volatile bsp_can_frame_t *slot;
        uint8_t i;

        if (HAL_FDCAN_GetRxMessage(hfdcan, CAN_FIFO, &hdr, data) != HAL_OK) {
            break;
        }
        pending--;

        if (hdr.FDFormat != FDCAN_CLASSIC_CAN ||
            hdr.RxFrameType != FDCAN_DATA_FRAME ||
            hdr.IdType != FDCAN_STANDARD_ID) {
            continue;
        }

        head = s_rx_head;
        tail = s_rx_tail;
        if ((head - tail) >= CAN_RX_QUEUE_SIZE) {
            s_rx_dropped++;
            continue;
        }

        __DMB();
        slot = &s_rx_queue[head % CAN_RX_QUEUE_SIZE];
        slot->id = hdr.Identifier;
        slot->dlc = (uint8_t)((hdr.DataLength > 8u) ? 8u : hdr.DataLength);
        slot->is_ext = (hdr.IdType == FDCAN_EXTENDED_ID) ? 1u : 0u;
        for (i = 0u; i < 8u; i++) {
            slot->data[i] = (i < slot->dlc) ? data[i] : 0u;
        }
        __DMB();
        s_rx_head = head + 1u;
    }
}

int bsp_can_busoff_clear(void)
{
    (void)HAL_FDCAN_Stop(&hfdcan1);

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        s_started = 0;
        return BSP_EBUS;
    }

    s_started = 1;
    return BSP_OK;
}
