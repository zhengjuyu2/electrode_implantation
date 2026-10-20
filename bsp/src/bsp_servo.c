/**
 * @file    bsp_servo.c
 * @brief   伺服电缸协议实现（USART3，921600 8N1，设备 ID = 1）。
 *
 * 对应 ESP32 侧 `common_components/servo_cylinder/servo_frame.c` +
 * `servo_cylinder.c`：帧解析、校验、命令封装都在这里完成，上层只调
 * `bsp_servo_extend()` / `bsp_servo_read_status()`。
 *
 * 与旧固件的一处差异：旧解析器只认 SOF = AA 55，而旧固件自己发的是 55 AA，
 * 这里两种顺序都接受（仍要求两字节不同），避免同一台电缸在不同固件版本上不合。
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

    /* 与调用方的握手 */
    volatile uint8_t   done;
    uint8_t            expect_cmd;
    bsp_servo_status_t status;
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
    switch (s.st) {
    case PS_SOF:
        if (c == 0x55u || c == 0xAAu) {
            if (s.first_sof == 0u) {
                s.first_sof = c;
            } else if (s.first_sof != c) {
                s.st = PS_LEN;
                s.sum = 0;
            } else {
                s.first_sof = c;
            }
        } else {
            s.first_sof = 0;
        }
        break;

    case PS_LEN:
        s.len = c;
        s.sum = c;
        if (s.len < 3u) {
            parser_reset();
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
        if (!s.done && s.id == SERVO_ID && s.cmd == s.expect_cmd &&
            (uint8_t)s.sum == c && s.plen == STATUS_PAYLOAD) {
            status_from_payload(&s.status);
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
    uint8_t  i;

    buf[0] = 0x55u;
    buf[1] = 0xAAu;

    buf[2] = (uint8_t)(n + 3u);
    sum = buf[2];

    buf[3] = (uint8_t)SERVO_ID;
    sum += buf[3];

    buf[4] = cmd;
    sum += cmd;

    buf[5] = (uint8_t)(reg & 0xFFu);
    sum += buf[5];

    buf[6] = (uint8_t)(reg >> 8);
    sum += buf[6];

    for (i = 0; i < n; i++) {
        buf[7u + i] = pl[i];
        sum += pl[i];
    }

    buf[7u + n] = (uint8_t)sum;

    return (uint8_t)(n + 8u);
}

static int send_and_wait(uint8_t cmd, uint16_t reg, const uint8_t *pl, uint8_t n,
                         bsp_servo_status_t *st, uint32_t timeout_ms)
{
    uint8_t  buf[FRAME_MAX];
    uint8_t  len;
    uint32_t deadline;

    len = build_frame(buf, cmd, reg, pl, n);

    s.expect_cmd = cmd;
    s.done = 0;

    if (HAL_UART_Transmit(&huart3, buf, len, 50u) != HAL_OK) {
        return BSP_EBUS;
    }

    deadline = bsp_port_millis() + timeout_ms;
    while (s.done == 0u) {
        if ((int32_t)(bsp_port_millis() - deadline) >= 0) {
            return BSP_ETIMEOUT;
        }
        bsp_port_delay_ms(1u);
    }

    if (st != NULL) {
        *st = s.status;
    }
    return BSP_OK;
}

int bsp_servo_init(void)
{
    parser_reset();
    s.done = 0;
    s.expect_cmd = 0u;
    return bsp_port_uart3_rx_start(servo_feed_byte);
}

int bsp_servo_extend(uint16_t speed, uint16_t pos,
                     bsp_servo_status_t *st, uint32_t timeout_ms)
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

    return send_and_wait(CMD_WR_REGISTER, REG_MOTION, pl, (uint8_t)sizeof(pl),
                         st, (timeout_ms != 0u) ? timeout_ms : BSP_SERVO_DEFAULT_TIMEOUT);
}

int bsp_servo_read_status(bsp_servo_status_t *st, uint32_t timeout_ms)
{
    return send_and_wait(CMD_RD_STATUS, 0u, NULL, 0u, st,
                         (timeout_ms != 0u) ? timeout_ms : BSP_SERVO_DEFAULT_TIMEOUT);
}

int bsp_servo_stop(void)
{
    const uint8_t pl[2] = { 0x01u, 0x00u };
    uint8_t buf[FRAME_MAX];
    uint8_t len = build_frame(buf, CMD_WR_REGISTER, REG_STOP, pl, 2u);

    return (HAL_UART_Transmit(&huart3, buf, len, 50u) == HAL_OK) ? BSP_OK : BSP_EBUS;
}

int bsp_servo_ping(void)
{
    int rc = bsp_servo_read_status(NULL, 100u);

    return (rc == BSP_ETIMEOUT) ? BSP_ENODEV : rc;
}
