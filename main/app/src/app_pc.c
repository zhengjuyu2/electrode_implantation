#include <stddef.h>
#include <string.h>

#include "app_pc.h"
#include "app_config.h"
#include "app_system.h"
#include "app_imu_remote.h"
#include "bsp_i2c.h"

#define PC_COMMAND_SIZE 16u
#define PC_REPORT_SIZE 50u
#define PC_TRANSFER_TIMEOUT_MS 2u

static uint8_t s_rx[PC_COMMAND_SIZE];
static uint8_t s_rx_length;
static uint8_t s_tx[PC_REPORT_SIZE];
static uint8_t s_tx_offset;
static uint32_t s_session;
static uint32_t s_counter;
static uint32_t s_sequence;
static uint32_t s_last_command_ms;
static uint32_t s_last_byte_ms;
static uint32_t s_next_poll_ms;
static uint32_t s_next_report_ms;

static uint16_t crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t index;
    uint8_t bit;
    for (index = 0u; index < length; index++) {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0u; bit < 8u; bit++) {
            crc = (uint16_t)((crc & 0x8000u) ? (crc << 1) ^ 0x1021u : crc << 1);
        }
    }
    return crc;
}

static uint32_t get_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
        ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static void consume_command(uint32_t now_ms)
{
    uint32_t session;
    uint32_t counter;
    uint16_t received_crc = (uint16_t)s_rx[14] | ((uint16_t)s_rx[15] << 8);

    if (s_rx[0] != 0xA5u || s_rx[1] != 0x5Au || s_rx[2] != 1u ||
        s_rx[3] < 1u || s_rx[3] > 3u || s_rx[12] != 0u || s_rx[13] != 0u ||
        received_crc != crc16(s_rx, 14u)) {
        memmove(s_rx, s_rx + 1, PC_COMMAND_SIZE - 1u);
        s_rx_length--;
        return;
    }
    s_rx_length = 0u;
    session = get_u32(s_rx + 4);
    counter = get_u32(s_rx + 8);
    if (session == 0u) return;
    if (s_rx[3] == 1u && session != s_session) {
        s_session = session;
        s_counter = counter;
        s_sequence = 0u;
        s_tx_offset = PC_REPORT_SIZE;
        s_next_report_ms = now_ms;
    } else if (session != s_session || (int32_t)(counter - s_counter) <= 0) {
        return;
    }
    s_counter = counter;
    s_last_command_ms = now_ms;
    if (s_rx[3] == 3u) {
        s_session = 0u;
        s_tx_offset = PC_REPORT_SIZE;
    }
}

static void prepare_report(uint32_t now_ms)
{
    app_system_status_t status;
    uint8_t online;
    uint8_t protection = 0u;
    app_system_get_status(&status);
    online = status.remote.heartbeat_valid && status.remote.status_valid &&
        (uint32_t)(now_ms - status.remote.heartbeat_ms) <= APP_CAN_HEARTBEAT_TIMEOUT_MS &&
        (uint32_t)(now_ms - status.remote.status_ms) <= APP_CAN_STATUS_TIMEOUT_MS;
    if (online) {
        if (status.remote.forward_blocked) protection |= 0x01u;
        if (status.remote.fault == 1u || status.remote.status_fault == 1u) protection |= 0x02u;
        if (status.remote.fault != 0u || status.remote.status_fault != 0u) protection |= 0x08u;
    }
    if (status.state == APP_UI_FAULT) protection |= 0x04u;

    memset(s_tx, 0, sizeof(s_tx));
    s_tx[0] = 0xA5u;
    s_tx[1] = 0x5Au;
    s_tx[2] = 2u;
    s_tx[3] = 0x80u;
    put_u32(s_tx + 4, s_session);
    put_u32(s_tx + 8, s_sequence++);
    put_u32(s_tx + 12, now_ms);
    put_u16(s_tx + 16, status.remote.actual_speed);
    put_u16(s_tx + 18, (uint16_t)status.remote.force_mn);
    put_u16(s_tx + 20, (uint16_t)status.remote.actual_position);
    if (online) {
        s_tx[22] = (uint8_t)(0x01u |
            (status.remote.actual_speed_valid ? 0x02u : 0u) |
            (status.remote.force_valid ? 0x04u : 0u) |
            (status.remote.position_valid ? 0x08u : 0u) |
            (status.remote.execution_valid ? 0x10u : 0u));
    }
    s_tx[23] = status.remote.servo_forward;
    s_tx[24] = status.remote.motor_phase;
    s_tx[25] = protection;
    s_tx[26] = status.remote.state;
    s_tx[27] = status.remote.fault;
    put_u16(s_tx + 28, (uint16_t)status.count);
    put_u32(s_tx + 30, s_counter);
    if (status.pedal_valid) {
        s_tx[34] = (uint8_t)(0x01u | (status.pedal2_pressed ? 0x02u : 0u));
    }
    if (online && status.remote.position_valid && status.up_position > status.down_position) {
        int32_t progress = ((int32_t)status.remote.actual_position - status.down_position) *
            1000 / (status.up_position - status.down_position);
        if (progress < 0) progress = 0;
        if (progress > 1000) progress = 1000;
        s_tx[34] |= 0x04u;
        put_u16(s_tx + 36, (uint16_t)progress);
    }
    if (online && app_imu_remote_valid(now_ms)) {
        float quaternion[4];
        uint8_t component;
        app_imu_remote_quaternion(quaternion);
        s_tx[35] = 0x01u;
        for (component = 0u; component < 4u; component++) {
            float value = quaternion[component] * 16384.0f;
            if (value > 16384.0f) value = 16384.0f;
            if (value < -16384.0f) value = -16384.0f;
            put_u16(s_tx + 38u + component * 2u,
                (uint16_t)(int16_t)(value >= 0.0f ? value + 0.5f : value - 0.5f));
        }
    }
    put_u16(s_tx + 48, crc16(s_tx, 48u));
    s_tx_offset = 0u;
}

void app_pc_init(void)
{
    s_session = 0u;
    s_rx_length = 0u;
    s_tx_offset = PC_REPORT_SIZE;
    s_next_poll_ms = 0u;
}

void app_pc_step(uint32_t now_ms)
{
    uint8_t received;
    uint16_t chunk;
    if ((int32_t)(now_ms - s_next_poll_ms) < 0) return;
    s_next_poll_ms = now_ms + 2u;
    if (s_rx_length != 0u && (uint32_t)(now_ms - s_last_byte_ms) > 250u) {
        s_rx_length = 0u;
    }
    if (bsp_i2c_read(APP_PC_I2C_ADDRESS, &received, 1u, PC_TRANSFER_TIMEOUT_MS) == BSP_OK) {
        s_last_byte_ms = now_ms;
        s_rx[s_rx_length++] = received;
        if (s_rx_length == PC_COMMAND_SIZE) consume_command(now_ms);
    }
    if (s_session == 0u) return;
    if ((uint32_t)(now_ms - s_last_command_ms) >= APP_PC_SESSION_TIMEOUT_MS) {
        s_session = 0u;
        s_tx_offset = PC_REPORT_SIZE;
        return;
    }
    if (s_tx_offset == PC_REPORT_SIZE) {
        if ((int32_t)(now_ms - s_next_report_ms) < 0) return;
        prepare_report(now_ms);
        s_next_report_ms = now_ms + APP_PC_REPORT_PERIOD_MS;
    }
    chunk = (uint16_t)(PC_REPORT_SIZE - s_tx_offset);
    if (chunk > 8u) chunk = 8u;
    if (bsp_i2c_write(APP_PC_I2C_ADDRESS, s_tx + s_tx_offset, chunk,
                      PC_TRANSFER_TIMEOUT_MS) == BSP_OK) {
        s_tx_offset = (uint8_t)(s_tx_offset + chunk);
    } else {
        s_tx_offset = PC_REPORT_SIZE;
    }
}
