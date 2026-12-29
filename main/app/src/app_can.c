#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#include "app_can.h"
#include "app_config.h"
#include "app_imu_remote.h"
#include "bsp_board.h"
#include "bsp_can.h"

static app_can_snapshot_t s_snapshot;
static uint8_t s_initialized;

static struct {
    uint8_t sequence;
    uint8_t next_part;
    uint8_t active;
    uint8_t flags;
    uint8_t node_state;
    uint16_t force_sequence;
    uint32_t started_ms;
    app_imu_remote_sample_t sample;
    int32_t force_raw;
} s_raw_sensor;

static struct {
    uint8_t source_seen;
    uint8_t source_sequence;
    uint8_t force_seen;
    uint8_t ready;
    uint8_t valid;
    uint8_t over_count;
    uint8_t result_pending;
    uint16_t force_sequence;
    uint32_t source_ms;
    uint32_t received_ms;
    uint32_t sample_ms;
    uint32_t warmup;
    uint32_t tare_count;
    int64_t tare_sum;
    float tare_gravity_sum[3];
    float tare_gravity[3];
    float tare_reference[3];
    float gravity[3];
    int32_t offset;
    int32_t filtered;
    int32_t compensation;
    int32_t relative;
    int32_t raw_window[3];
    int32_t corrected_window[3];
    uint8_t filter_count;
    uint8_t filter_next;
} s_force;

#if APP_FORCE_CAL_PRINT_ENABLE
static struct {
    char line[384];
    uint16_t length;
    uint16_t offset;
    uint32_t started_ms;
    uint32_t last_ms;
} s_print;
#endif

int app_can_send_command(app_can_command_t command, uint8_t motor_key,
                         uint16_t position, uint16_t speed, uint8_t sequence,
                         uint32_t timeout_ms)
{
    bsp_can_frame_t frame;

    if (command > APP_CAN_CMD_FORCE_AUTO_RESET || motor_key > 1u || position > 2000u ||
        speed > 500u) {
        return BSP_EINVAL;
    }

    memset(&frame, 0, sizeof(frame));
    frame.id = APP_CAN_COMMAND_ID;
    frame.dlc = 8u;
    frame.data[0] = command == APP_CAN_CMD_FORCE_AUTO_RESET ? (uint8_t)APP_CAN_CMD_RESET : (uint8_t)command;
    frame.data[1] = command == APP_CAN_CMD_FORCE_AUTO_RESET ? 0x02u : motor_key;
    frame.data[2] = (uint8_t)position;
    frame.data[3] = (uint8_t)(position >> 8);
    frame.data[4] = (uint8_t)speed;
    frame.data[5] = (uint8_t)(speed >> 8);
    frame.data[6] = sequence;
    return bsp_can_send(&frame, timeout_ms);
}

int app_can_send_stop(uint8_t motor_key, uint8_t sequence, uint32_t timeout_ms)
{
    return app_can_send_command(APP_CAN_CMD_STOP, motor_key, 0u, 0u,
                                sequence, timeout_ms);
}

static int16_t get_i16(const uint8_t *data)
{
    uint16_t value = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    return (int16_t)value;
}

static int32_t get_i32(const uint8_t *data)
{
    uint32_t value = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
        ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    return (int32_t)value;
}

static int16_t counts_to_mn(int32_t counts)
{
    float value = (float)counts * APP_FORCE_MN_PER_COUNT;

    if (value > 32767.0f) value = 32767.0f;
    if (value < -32768.0f) value = -32768.0f;
    return (int16_t)value;
}

static int32_t counts_to_mn10(int32_t counts)
{
    float value = (float)counts * APP_FORCE_MN_PER_COUNT * 10.0f;

    if (value > 327670.0f) value = 327670.0f;
    if (value < -327680.0f) value = -327680.0f;
    return (int32_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

static int32_t median3(const int32_t samples[3])
{
    int32_t first = samples[0];
    int32_t second = samples[1];
    int32_t third = samples[2];
    int32_t swap;

    if (first > second) { swap = first; first = second; second = swap; }
    if (second > third) { swap = second; second = third; third = swap; }
    if (first > second) { swap = first; first = second; second = swap; }
    return second;
}

static void reset_tare(void)
{
    s_force.tare_count = 0u;
    s_force.tare_sum = 0;
    memset(s_force.tare_gravity_sum, 0, sizeof(s_force.tare_gravity_sum));
}

static uint8_t sample_stationary(const float gravity[3])
{
    const app_imu_remote_sample_t *sample = &s_raw_sensor.sample;
    float norm_sq = 0.0f;
    float gyro_sq = 0.0f;

    for (uint8_t axis = 0u; axis < 3u; axis++) {
        float accel = (float)sample->accel_mg[axis] * 0.001f;
        float gyro = (float)sample->gyro_cdps[axis] * 0.01f;
        norm_sq += accel * accel;
        gyro_sq += gyro * gyro;
        if (s_force.tare_count != 0u &&
            fabsf(gravity[axis] - s_force.tare_reference[axis]) > 0.02f) {
            return 0u;
        }
    }
    return norm_sq >= 0.95f * 0.95f && norm_sq <= 1.05f * 1.05f &&
        gyro_sq <= APP_IMU_ALIGN_GYRO_DPS * APP_IMU_ALIGN_GYRO_DPS;
}

static uint8_t force_valid(uint32_t now_ms)
{
    return s_force.ready && s_force.valid &&
        (uint32_t)(now_ms - s_force.sample_ms) <= APP_FORCE_RESULT_TIMEOUT_MS;
}

static uint8_t accel_gravity(const app_imu_remote_sample_t *sample,
                             float gravity[3])
{
    float norm;

    gravity[0] = (float)sample->accel_mg[0] * 0.001f;
    gravity[1] = (float)sample->accel_mg[1] * 0.001f;
    gravity[2] = (float)sample->accel_mg[2] * 0.001f;
    norm = sqrtf(gravity[0] * gravity[0] + gravity[1] * gravity[1] +
                 gravity[2] * gravity[2]);
    if (norm < 0.80f || norm > 1.20f) return 0u;
    gravity[0] /= norm;
    gravity[1] /= norm;
    gravity[2] /= norm;
    return 1u;
}

static void process_raw_sensor(uint32_t now_ms)
{
    float compensation;
    float measured_gravity[3];
    uint8_t gravity_valid;
    uint8_t force_sample_valid;
    uint32_t elapsed;

    if (s_force.source_seen) {
        elapsed = (uint32_t)(s_raw_sensor.sample.timestamp_ms - s_force.source_ms);
        if (elapsed == 0u) {
            return;
        }
        if ((int32_t)elapsed < 0) {
            memset(&s_force, 0, sizeof(s_force));
            app_imu_remote_init();
        } else if (elapsed > 30u ||
                   (uint32_t)(now_ms - s_force.received_ms) > 100u) {
            s_force.filter_count = 0u;
            s_force.over_count = 0u;
            if (!s_force.ready) reset_tare();
        }
    }
    s_force.source_seen = 1u;
    s_force.source_sequence = s_raw_sensor.sequence;
    s_force.source_ms = s_raw_sensor.sample.timestamp_ms;
    s_force.received_ms = now_ms;
    s_force.result_pending = 1u;
    app_imu_remote_update(&s_raw_sensor.sample, now_ms);
    force_sample_valid = (s_raw_sensor.flags & 1u) != 0u;

    gravity_valid = app_imu_remote_gravity(s_force.gravity);
    if (!gravity_valid) {
        gravity_valid = accel_gravity(&s_raw_sensor.sample, measured_gravity);
        if (gravity_valid) {
            memcpy(s_force.gravity, measured_gravity,
                   sizeof(s_force.gravity));
        }
    }
    if (!force_sample_valid) {
        s_force.valid = 0u;
        s_force.filter_count = 0u;
        s_force.over_count = 0u;
        if (!s_force.ready) reset_tare();
        return;
    }
    if (s_force.force_seen &&
        s_force.force_sequence == s_raw_sensor.force_sequence) {
        return;
    }
    s_force.force_seen = 1u;
    s_force.force_sequence = s_raw_sensor.force_sequence;
    s_force.valid = 0u;

    if (s_force.warmup < APP_FORCE_WARMUP_DISCARD) {
        s_force.warmup++;
        return;
    }
    if (!s_force.ready) {
        if (!gravity_valid || !sample_stationary(s_force.gravity)) {
            reset_tare();
            s_force.filter_count = 0u;
            s_force.filter_next = 0u;
            return;
        }
        if (s_force.tare_count == 0u) {
            memcpy(s_force.tare_reference, s_force.gravity,
                   sizeof(s_force.tare_reference));
        }
        s_force.raw_window[s_force.filter_next] = s_raw_sensor.force_raw;
        s_force.filter_next = (uint8_t)((s_force.filter_next + 1u) % 3u);
        if (s_force.filter_count < 3u) s_force.filter_count++;
        if (s_force.filter_count < 3u) return;
        s_force.tare_sum += median3(s_force.raw_window);
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            s_force.tare_gravity_sum[axis] += s_force.gravity[axis];
        }
        if (++s_force.tare_count == APP_FORCE_TARE_SAMPLES) {
            s_force.offset = (int32_t)(s_force.tare_sum /
                (int64_t)APP_FORCE_TARE_SAMPLES);
            for (uint8_t axis = 0u; axis < 3u; axis++) {
                s_force.tare_gravity[axis] = s_force.tare_gravity_sum[axis] /
                    (float)APP_FORCE_TARE_SAMPLES;
            }
            s_force.ready = 1u;
            s_force.filter_count = 0u;
            s_force.filter_next = 0u;
        }
        return;
    }

    if (gravity_valid) {
        compensation = APP_FORCE_GRAVITY_KX_COUNTS *
            (s_force.gravity[0] - s_force.tare_gravity[0]) +
            APP_FORCE_GRAVITY_KY_COUNTS *
            (s_force.gravity[1] - s_force.tare_gravity[1]) +
            APP_FORCE_GRAVITY_KZ_COUNTS *
            (s_force.gravity[2] - s_force.tare_gravity[2]);
    } else {
        compensation = 0.0f;
    }
    s_force.compensation = (int32_t)(compensation >= 0.0f ?
        compensation + 0.5f : compensation - 0.5f);
    s_force.raw_window[s_force.filter_next] = s_raw_sensor.force_raw;
    s_force.corrected_window[s_force.filter_next] = s_raw_sensor.force_raw -
        s_force.offset - s_force.compensation;
    s_force.filter_next = (uint8_t)((s_force.filter_next + 1u) % 3u);
    if (s_force.filter_count < 3u) s_force.filter_count++;
    if (s_force.filter_count < 3u) return;
    s_force.filtered = median3(s_force.raw_window);
    s_force.relative = median3(s_force.corrected_window);
    s_force.valid = 1u;
    s_force.sample_ms = now_ms;

    if (s_force.relative >= APP_FORCE_THRESHOLD_COUNTS) {
        if (s_force.over_count < APP_FORCE_CONSECUTIVE) s_force.over_count++;
    } else {
        s_force.over_count = 0u;
    }
}

static void handle_raw_sensor(const bsp_can_frame_t *frame, uint32_t now_ms)
{
    uint8_t part;

    if (frame->dlc != 8u || frame->data[1] >= 4u) return;
    part = frame->data[1];
    if (part == 0u) {
        s_raw_sensor.sequence = frame->data[0];
        s_raw_sensor.next_part = 0u;
        s_raw_sensor.started_ms = now_ms;
        s_raw_sensor.active = 1u;
    }
    if (!s_raw_sensor.active ||
        (uint32_t)(now_ms - s_raw_sensor.started_ms) > 40u ||
        frame->data[0] != s_raw_sensor.sequence ||
        part != s_raw_sensor.next_part) {
        s_raw_sensor.active = 0u;
        return;
    }
    if (part == 0u) {
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            s_raw_sensor.sample.accel_mg[axis] =
                get_i16(&frame->data[2u + axis * 2u]);
        }
    } else if (part == 1u) {
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            s_raw_sensor.sample.gyro_cdps[axis] =
                get_i16(&frame->data[2u + axis * 2u]);
        }
    } else if (part == 2u) {
        s_raw_sensor.force_raw = get_i32(&frame->data[2]);
        s_raw_sensor.force_sequence = (uint16_t)get_i16(&frame->data[6]);
    } else {
        s_raw_sensor.active = 0u;
        if ((frame->data[6] & 0xFEu) != 0xA0u || frame->data[7] > 4u ||
            s_raw_sensor.force_raw < -8388608L ||
            s_raw_sensor.force_raw > 8388607L) return;
        s_raw_sensor.flags = frame->data[6];
        s_raw_sensor.node_state = frame->data[7];
        s_raw_sensor.sample.timestamp_ms = (uint32_t)get_i32(&frame->data[2]);
        process_raw_sensor(now_ms);
        return;
    }
    s_raw_sensor.next_part++;
}

static void send_force_result(uint32_t now_ms)
{
    bsp_can_frame_t frame;
    uint8_t flags = s_force.ready ? 0x01u : 0u;
    uint32_t relative = (uint32_t)s_force.relative;

    if (!s_force.result_pending) return;
    if ((uint32_t)(now_ms - s_force.received_ms) > 40u) {
        s_force.result_pending = 0u;
        return;
    }
    if (force_valid(now_ms)) {
        flags |= 0x02u;
        if (s_force.relative < APP_FORCE_THRESHOLD_COUNTS) flags |= 0x04u;
        if (s_force.over_count >= APP_FORCE_CONSECUTIVE) flags |= 0x08u;
    }
    if (!force_valid(now_ms) ||
        (float)s_force.relative * APP_FORCE_MN_PER_COUNT <
            (float)APP_FORCE_FORWARD_STOP_MN) flags |= 0x10u;
    memset(&frame, 0, sizeof(frame));
    frame.id = APP_CAN_FORCE_RESULT_ID;
    frame.dlc = 8u;
    frame.data[0] = s_force.source_sequence;
    frame.data[1] = flags;
    for (uint8_t index = 0u; index < 4u; index++) {
        frame.data[2u + index] = (uint8_t)(relative >> (8u * index));
    }
    frame.data[6] = (uint8_t)s_force.source_ms;
    frame.data[7] = (uint8_t)(s_force.source_ms >> 8);
    if (bsp_can_send(&frame, 0u) == BSP_OK) s_force.result_pending = 0u;
}

#if APP_FORCE_CAL_PRINT_ENABLE
static void service_calibration_print(uint32_t now_ms)
{
    static const char *const directions[] = {
        "other", "+Xg", "-Xg", "+Yg", "-Yg", "+Zg", "-Zg"
    };
    uint8_t direction = 0u;
    uint8_t axis = 0u;
    uint16_t length;
    int written;
    float quaternion[4];

    if (s_print.length != 0u) {
        if ((uint32_t)(now_ms - s_print.started_ms) > 300u) {
            s_print.length = 0u;
            return;
        }
        length = s_print.length - s_print.offset;
        if (length > 8u) length = 8u;
        if (bsp_debug_write_chunk(&s_print.line[s_print.offset], length) != BSP_OK) {
            return;
        }
        s_print.offset += length;
        if (s_print.offset == s_print.length) s_print.length = 0u;
        return;
    }
    if ((uint32_t)(now_ms - s_print.last_ms) < 1000u) return;
    s_print.last_ms = now_ms;
    if (!s_force.source_seen ||
        (uint32_t)(now_ms - s_force.received_ms) > 1000u) return;
    for (uint8_t index = 1u; index < 3u; index++) {
        if (fabsf(s_force.gravity[index]) > fabsf(s_force.gravity[axis])) {
            axis = index;
        }
    }
    if (fabsf(s_force.gravity[axis]) >= 0.85f) {
        direction = (uint8_t)(1u + axis * 2u +
            (s_force.gravity[axis] < 0.0f ? 1u : 0u));
    }
    app_imu_remote_quaternion(quaternion);
    written = snprintf(s_print.line, sizeof(s_print.line),
        "CAL %lu dir=%s g[mg]=%d,%d,%d raw=%ld filt=%ld tare=%ld d=%ld comp=%ld rel=%ld force10=%ld ready=%u valid=%u n=%lu src=%u fseq=%u fflag=%u q[e4]=%d,%d,%d,%d tg[mg]=%d,%d,%d imu=%u\r\n",
        (unsigned long)s_force.source_ms, directions[direction],
        (int)(s_force.gravity[0] * 1000.0f),
        (int)(s_force.gravity[1] * 1000.0f),
        (int)(s_force.gravity[2] * 1000.0f),
        (long)s_raw_sensor.force_raw, (long)s_force.filtered,
        (long)s_force.offset, (long)(s_force.filtered - s_force.offset),
        (long)s_force.compensation, (long)s_force.relative,
        (long)counts_to_mn10(s_force.relative),
        (unsigned int)s_force.ready,
        (unsigned int)force_valid(now_ms), (unsigned long)s_force.tare_count,
        (unsigned int)s_raw_sensor.sequence,
        (unsigned int)s_raw_sensor.force_sequence,
        (unsigned int)(s_raw_sensor.flags & 1u),
        (int)(quaternion[0] * 10000.0f), (int)(quaternion[1] * 10000.0f),
        (int)(quaternion[2] * 10000.0f), (int)(quaternion[3] * 10000.0f),
        (int)(s_force.tare_gravity[0] * 1000.0f),
        (int)(s_force.tare_gravity[1] * 1000.0f),
        (int)(s_force.tare_gravity[2] * 1000.0f),
        (unsigned int)app_imu_remote_valid(now_ms));
    if (written > 0 && (uint32_t)written < sizeof(s_print.line)) {
        s_print.offset = 0u;
        s_print.length = (uint16_t)written;
        s_print.started_ms = now_ms;
    }
}
#endif

static void handle_frame(const bsp_can_frame_t *frame, uint32_t now_ms)
{
    if (frame->id == APP_CAN_RAW_SENSOR_ID) {
        handle_raw_sensor(frame, now_ms);
        return;
    }
    if (frame->id == APP_CAN_STATUS_ID && frame->dlc >= 8u) {
        s_snapshot.state = frame->data[0];
        s_snapshot.fault = frame->data[1];
        s_snapshot.status_state = frame->data[0];
        s_snapshot.status_fault = frame->data[1];
        s_snapshot.position = get_i16(&frame->data[4]);
        s_snapshot.actual_position = s_snapshot.position;
        s_snapshot.position_valid = (frame->data[7] & 0x08u) != 0u;
        s_snapshot.last_command_sequence = frame->data[6];
        s_snapshot.flags = frame->data[7];
        s_snapshot.status_ms = now_ms;
        s_snapshot.status_valid = 1u;
        s_snapshot.status_generation++;
    } else if (frame->id == APP_CAN_HEARTBEAT_ID && frame->dlc >= 3u) {
        s_snapshot.state = frame->data[0];
        s_snapshot.fault = frame->data[1];
        s_snapshot.heartbeat_sequence = frame->data[2];
        s_snapshot.heartbeat_ms = now_ms;
        s_snapshot.heartbeat_valid = 1u;
        s_snapshot.speed_valid = frame->dlc >= 5u;
        s_snapshot.actual_speed_valid = frame->dlc >= 8u &&
            (frame->data[7] & 0x01u) != 0u;
        s_snapshot.execution_valid = frame->dlc >= 8u &&
            (frame->data[7] & 0x80u) != 0u &&
            ((frame->data[7] >> 2) & 0x07u) <= 6u;
        s_snapshot.servo_forward = s_snapshot.execution_valid &&
            (frame->data[7] & 0x02u) != 0u;
        s_snapshot.motor_phase = s_snapshot.execution_valid ?
            (uint8_t)((frame->data[7] >> 2) & 0x07u) : 0u;
        if (s_snapshot.actual_speed_valid) {
            s_snapshot.actual_speed = (uint16_t)frame->data[5] |
                ((uint16_t)frame->data[6] << 8);
        }
        if (s_snapshot.speed_valid) {
            s_snapshot.speed = (uint16_t)frame->data[3] |
                ((uint16_t)frame->data[4] << 8);
            s_snapshot.speed_generation++;
        }
    } else if (frame->id == APP_CAN_EMCY_ID && frame->dlc >= 8u) {
        s_snapshot.fault = frame->data[0];
        s_snapshot.state = frame->data[1];
        s_snapshot.emcy_force_mn = get_i16(&frame->data[2]);
        s_snapshot.event_sequence = frame->data[6];
        s_snapshot.emcy_ms = now_ms;
        s_snapshot.emcy_valid = 1u;
    }
}

int app_can_init(uint32_t now_ms)
{
    (void)now_ms;
    if (s_initialized) return BSP_OK;
    if (bsp_can_set_filter(0u, 0u) != BSP_OK) return BSP_EBUS;
    memset(&s_snapshot, 0, sizeof(s_snapshot));
    memset(&s_raw_sensor, 0, sizeof(s_raw_sensor));
    memset(&s_force, 0, sizeof(s_force));
    s_snapshot.forward_blocked = 1u;
    app_imu_remote_init();
#if APP_FORCE_CAL_PRINT_ENABLE
    memset(&s_print, 0, sizeof(s_print));
#endif
    s_initialized = 1u;
    (void)bsp_debug_write_chunk("MAIN_OK\r", 8u);
    (void)bsp_debug_write_chunk("\n", 1u);
    return BSP_OK;
}

void app_can_step(uint32_t now_ms)
{
    bsp_can_frame_t frame;
    uint8_t count;

    if (!s_initialized && app_can_init(now_ms) != BSP_OK) return;
    for (count = 0u; count < APP_CAN_RX_BURST; count++) {
        if (bsp_can_recv(&frame, 0u) != BSP_OK) break;
        if (frame.is_ext == 0u) handle_frame(&frame, now_ms);
    }
    s_snapshot.force_mn = counts_to_mn(s_force.relative);
    s_snapshot.force_valid = force_valid(now_ms);
    s_snapshot.forward_blocked = !s_snapshot.force_valid ||
        (float)s_force.relative * APP_FORCE_MN_PER_COUNT <
            (float)APP_FORCE_FORWARD_STOP_MN;
    send_force_result(now_ms);
#if APP_FORCE_CAL_PRINT_ENABLE
    service_calibration_print(now_ms);
#endif
}

int app_can_get_snapshot(app_can_snapshot_t *snapshot)
{
    if (snapshot == NULL) return BSP_EINVAL;
    if (!s_initialized) return BSP_ENODEV;
    *snapshot = s_snapshot;
    return BSP_OK;
}
