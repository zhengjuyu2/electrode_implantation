/**
 * @file    bsp_servo.c
 * @brief   伺服电缸协议实现（USART3，921600 8N1，设备 ID = 1）。
 *
 * 对应 ESP32 侧 `common_components/servo_cylinder/servo_frame.c` +
 * `servo_cylinder.c`：帧解析、校验、命令封装都在这里完成，上层只调
 * `bsp_servo_extend()` / `bsp_servo_read_status()`。
 *
 * 按设备协议区分方向：请求帧头为 55 AA，应答帧头为 AA 55。
 */
#include <string.h>

#include "main.h"
#include "usart.h"
#include "bsp_err.h"
#include "bsp_port.h"
#include "bsp_servo.h"

#define SERVO_ID          1u
#define CMD_RD_STATUS     0x30u
#define CMD_RD_REGISTER   0x31u
#define CMD_WR_REGISTER   0x32u
#define REG_MOTION        0x0025u
#define REG_STOP          0x001Au
#define STATUS_PAYLOAD    12u
#define FRAME_MAX         (STATUS_PAYLOAD + 8u)
#define PARSER_TIMEOUT_MS 2u
#define TX_TIMEOUT_MS     50u

typedef enum {
    PS_SOF = 0,
    PS_LEN,
    PS_ID,
    PS_CMD,
    PS_REG,
    PS_DATA,
    PS_CKSUM
} parser_state_t;

static struct {
    /* 解析器 */
    parser_state_t     st;
    uint8_t            first_sof;
    uint8_t            len;
    uint8_t            remain;      /* = len - 3，即 payload 字节数 */
    uint8_t            id;
    uint8_t            cmd;
    uint16_t           reg;
    uint8_t            idx;
    uint16_t           sum;
    uint8_t            payload[STATUS_PAYLOAD];
    uint8_t            plen;
    uint32_t           last_byte_ms;

    /* 与调用方的握手 */
    volatile uint8_t   done;
    volatile uint8_t   waiting;
    volatile uint8_t   tx_busy;
    uint8_t            expect_cmd;
    uint16_t           expect_reg;
    bsp_servo_status_t status;
    uint8_t            tx_buf[FRAME_MAX];
    uint8_t            active;
    uint8_t            stop_pending;
    uint8_t            tx_is_stop;
    uint32_t           started_ms;
    uint32_t           timeout_ms;
    uint32_t           tx_started_ms;
    int                result;
    bsp_servo_diagnostics_t diagnostic;
} s;

static void parser_reset(void)
{
    s.st = PS_SOF;
    s.first_sof = 0;
    s.len = 0;
    s.remain = 0;
    s.idx = 0;
    s.sum = 0;
    s.plen = 0;
}

static void status_from_payload(bsp_servo_status_t *out)
{
    out->target_pos = (int16_t)((uint16_t)s.payload[0] | ((uint16_t)s.payload[1] << 8));
    out->actual_pos = (int16_t)((uint16_t)s.payload[2] | ((uint16_t)s.payload[3] << 8));
    out->current    = (uint16_t)((uint16_t)s.payload[4] | ((uint16_t)s.payload[5] << 8));
    out->force      = (int16_t)((uint16_t)s.payload[6] | ((uint16_t)s.payload[7] << 8));
    out->force_raw  = (uint16_t)((uint16_t)s.payload[8] | ((uint16_t)s.payload[9] << 8));
    out->temp       = (int8_t)s.payload[10];
    out->err        = s.payload[11];
}

/* 中断上下文调用：必须短。 */
static void servo_feed_byte(uint8_t c)
{
    uint32_t now_ms = bsp_port_millis();

    if (s.waiting) {
        s.diagnostic.rx_bytes++;
        if (s.diagnostic.rx_len < BSP_SERVO_DIAG_RX_MAX) {
            s.diagnostic.rx[s.diagnostic.rx_len++] = c;
        }
    }
    if ((s.first_sof != 0u || s.st != PS_SOF) &&
        (uint32_t)(now_ms - s.last_byte_ms) > PARSER_TIMEOUT_MS) {
        if (s.waiting) {
            s.diagnostic.parser_timeouts++;
        }
        parser_reset();
    }
    s.last_byte_ms = now_ms;

    switch (s.st) {
    case PS_SOF:
        if (s.first_sof == 0xAAu && c == 0x55u) {
            s.st = PS_LEN;
            s.sum = 0;
        } else {
            s.first_sof = (c == 0xAAu) ? c : 0u;
        }
        break;

    case PS_LEN:
        s.len = c;
        s.sum = c;
        if (s.len < 3u || s.len > STATUS_PAYLOAD + 3u) {
            parser_reset();
            s.first_sof = (c == 0xAAu) ? c : 0u;
        } else {
            s.remain = (uint8_t)(s.len - 3u);
            s.st = PS_ID;
        }
        break;

    case PS_ID:
        s.id = c;
        s.sum += c;
        s.st = PS_CMD;
        break;

    case PS_CMD:
        s.sum += c;
        if (c == CMD_RD_STATUS || c == CMD_RD_REGISTER || c == CMD_WR_REGISTER) {
            s.cmd = c;
            s.idx = 0;
            s.st = PS_REG;
        } else {
            parser_reset();
        }
        break;

    case PS_REG:
        s.sum += c;
        if (s.idx == 0u) {
            s.reg = c;
            s.idx = 1;
        } else {
            s.reg |= (uint16_t)c << 8;
            s.idx = 0;
            s.st = (s.remain == 0u) ? PS_CKSUM : PS_DATA;
        }
        break;

    case PS_DATA:
        s.sum += c;
        if (s.idx < (uint8_t)sizeof(s.payload)) {
            s.payload[s.idx] = c;
        }
        s.idx++;
        if (s.idx >= s.remain) {
            s.plen = s.remain;
            s.st = PS_CKSUM;
        }
        break;

    case PS_CKSUM:
        if (s.waiting) {
            if ((uint8_t)s.sum == c) {
                s.diagnostic.valid_frames++;
            } else {
                s.diagnostic.checksum_errors++;
            }
        }
        if (s.waiting && !s.done && s.id == SERVO_ID && s.cmd == s.expect_cmd &&
            s.reg == s.expect_reg &&
            (uint8_t)s.sum == c && s.plen == STATUS_PAYLOAD) {
            status_from_payload(&s.status);
            s.status.timestamp_ms = now_ms;
            s.diagnostic.matched_frames++;
            __DMB();
            s.done = 1;
        }
        parser_reset();
        break;

    default:
        parser_reset();
        break;
    }
}

static uint8_t build_frame(uint8_t *buf, uint8_t cmd, uint16_t reg,
                           const uint8_t *pl, uint8_t n)
{
    uint16_t sum;
    uint8_t  index;
    uint8_t  offset = 5u;

    buf[0] = 0x55u;
    buf[1] = 0xAAu;

    buf[2] = (uint8_t)(n + (cmd == CMD_RD_STATUS ? 1u : 3u));
    sum = buf[2];

    buf[3] = (uint8_t)SERVO_ID;
    sum += buf[3];

    buf[4] = cmd;
    sum += cmd;

    if (cmd != CMD_RD_STATUS) {
        buf[offset] = (uint8_t)(reg & 0xFFu);
        sum += buf[offset++];
        buf[offset] = (uint8_t)(reg >> 8);
        sum += buf[offset++];
    }

    for (index = 0u; index < n; index++) {
        buf[offset] = pl[index];
        sum += buf[offset++];
    }

    buf[offset++] = (uint8_t)sum;

    return offset;
}

static int transmit_frame(uint8_t cmd, uint16_t reg, const uint8_t *pl, uint8_t n)
{
    uint8_t len = build_frame(s.tx_buf, cmd, reg, pl, n);
    HAL_StatusTypeDef rc;

    s.tx_started_ms = bsp_port_millis();
    s.tx_is_stop = (cmd == CMD_WR_REGISTER && reg == REG_STOP) ? 1u : 0u;
    if (!s.tx_is_stop) {
        memcpy(s.diagnostic.tx, s.tx_buf, len);
        s.diagnostic.tx_len = len;
    }
    s.tx_busy = 1u;
    rc = HAL_UART_Transmit_IT(&huart3, s.tx_buf, len);
    if (rc != HAL_OK) {
        s.tx_busy = 0u;
        return (rc == HAL_BUSY) ? BSP_EBUSY : BSP_EBUS;
    }
    if (!s.tx_is_stop) {
        s.diagnostic.tx_started++;
    }
    return BSP_OK;
}

static int start_request(uint8_t cmd, uint16_t reg, const uint8_t *pl, uint8_t n,
                         uint32_t timeout_ms)
{
    uint32_t primask;
    int rc;

    if (s.active || s.stop_pending || s.tx_busy) {
        return BSP_EBUSY;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    memset(&s.diagnostic, 0, sizeof(s.diagnostic));
    parser_reset();
    s.expect_cmd = cmd;
    s.expect_reg = reg;
    s.done = 0u;
    s.waiting = 1u;
    s.active = 1u;
    s.result = BSP_EBUSY;
    s.started_ms = bsp_port_millis();
    s.timeout_ms = (timeout_ms != 0u) ? timeout_ms : BSP_SERVO_DEFAULT_TIMEOUT;
    rc = transmit_frame(cmd, reg, pl, n);
    if (rc != BSP_OK) {
        s.waiting = 0u;
        s.active = 0u;
    }
    __set_PRIMASK(primask);
    return rc;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        if (!s.tx_is_stop) {
            s.diagnostic.tx_completed++;
        }
        s.tx_busy = 0u;
    }
}

void bsp_servo_step(void)
{
    uint32_t now_ms = bsp_port_millis();

    if (s.tx_busy && (uint32_t)(now_ms - s.tx_started_ms) >= TX_TIMEOUT_MS) {
        (void)HAL_UART_AbortTransmit(&huart3);
        s.tx_busy = 0u;
        if (s.tx_is_stop) {
            s.stop_pending = 1u;
        }
        if (s.active && s.result == BSP_EBUSY) {
            s.waiting = 0u;
            s.result = BSP_EBUS;
        }
    }

    if (s.stop_pending) {
        if (!s.tx_busy) {
            const uint8_t pl[2] = { 0x01u, 0x00u };
            if (transmit_frame(CMD_WR_REGISTER, REG_STOP, pl, 2u) == BSP_OK) {
                s.stop_pending = 0u;
            }
        }
        return;
    }

    if (s.active && s.result == BSP_EBUSY) {
        if (s.done && !s.tx_busy) {
            s.waiting = 0u;
            __DMB();
            s.result = BSP_OK;
        } else if ((uint32_t)(now_ms - s.started_ms) >= s.timeout_ms) {
            s.waiting = 0u;
            s.result = BSP_ETIMEOUT;
        }
    }
}

int bsp_servo_result(bsp_servo_status_t *st)
{
    int rc;

    if (!s.active) {
        return BSP_EINVAL;
    }
    rc = s.result;
    if (rc == BSP_EBUSY) {
        return rc;
    }
    if (rc == BSP_OK && st != NULL) {
        *st = s.status;
    }
    s.active = 0u;
    return rc;
}

int bsp_servo_init(void)
{
    memset(&s.diagnostic, 0, sizeof(s.diagnostic));
    parser_reset();
    s.done = 0u;
    s.waiting = 0u;
    s.tx_busy = 0u;
    s.active = 0u;
    s.stop_pending = 0u;
    s.expect_cmd = 0u;
    return bsp_port_uart3_rx_start(servo_feed_byte);
}

int bsp_servo_get_diagnostics(bsp_servo_diagnostics_t *diagnostic)
{
    uint32_t primask;

    if (diagnostic == NULL) {
        return BSP_EINVAL;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    *diagnostic = s.diagnostic;
    diagnostic->uart_error_flags = bsp_port_uart3_error_flags();
    diagnostic->uart_rx_active = huart3.RxState == HAL_UART_STATE_BUSY_RX ? 1u : 0u;
    __set_PRIMASK(primask);
    return BSP_OK;
}

int bsp_servo_extend(uint16_t speed, uint16_t pos,
                     uint32_t timeout_ms)
{
    uint8_t pl[10];

    if (speed > BSP_SERVO_SPEED_MAX || pos > BSP_SERVO_POS_MAX) {
        return BSP_EINVAL;
    }

    memset(pl, 0, sizeof(pl));
    pl[0] = 0x02u;
    pl[1] = 0x00u;
    pl[6] = (uint8_t)(speed & 0xFFu);
    pl[7] = (uint8_t)(speed >> 8);
    pl[8] = (uint8_t)(pos & 0xFFu);
    pl[9] = (uint8_t)(pos >> 8);

    return start_request(CMD_WR_REGISTER, REG_MOTION, pl, (uint8_t)sizeof(pl),
                         timeout_ms);
}

int bsp_servo_read_status(uint32_t timeout_ms)
{
    return start_request(CMD_RD_STATUS, 0u, NULL, 0u, timeout_ms);
}

int bsp_servo_stop(void)
{
    s.waiting = 0u;
    s.active = 0u;
    s.stop_pending = 1u;
    bsp_servo_step();
    return BSP_OK;
}

int bsp_servo_ping(void)
{
    return bsp_servo_read_status(100u);
}
