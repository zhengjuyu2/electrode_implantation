/**
 * @file    bsp_imu.c
 * @brief   板载惯性单元：LSM6DSO（六轴 + 温度）+ LIS2MDL（磁力计），I2C1 100 kHz。
 *
 * 与 ESP32 旧固件的差别：旧系统用的是外挂 JY901S（串口姿态模块，已在 ESP 侧注释掉），
 * 本版按新板 BOM 直接读板载两颗 MEMS，量纲统一成国际单位后给 app/imu.c。
 *
 * 关键寄存器（datasheet 版次不同但地址稳定）：
 *   LSM6DSO  WHO_AM_I 0x0F = 0x6C，CTRL1_XL 0x10，CTRL2_G 0x11，CTRL3_C 0x12，
 *            OUT_TEMP_L 0x20，OUTX_L_G 0x22，OUTX_L_A 0x28
 *   LIS2MDL  WHO_AM_I 0x4F = 0x40，CFG_REG_A 0x60，CFG_REG_C 0x62，OUTX_L_REG 0x68
 *
 * 标度（选 ±2 g / 250 dps / 100 Hz）：
 *   加速度 0.061 mg/LSB、角速度 8.75 mdps/LSB、温度 256 LSB/℃（25 ℃ 偏置）、
 *   磁场 1.5 mgauss/LSB = 0.15 µT/LSB
 */
#include "main.h"
#include "i2c.h"
#include "bsp_err.h"
#include "bsp_imu.h"
#include "bsp_port.h"
#include "lsm6dso_reg.h"
#include "lis2mdl_reg.h"
#include <stdio.h>

#define LSM6DSO_ADDR_A     0x6Au
#define LSM6DSO_ADDR_B     0x6Bu
#define LIS2MDL_ADDR       0x1Eu
#define I2C_TIMEOUT_MS     10u
#define IMU_RESET_TIMEOUT_MS 100u
#define MAG_SELF_TEST_SAMPLES 50u
#define MAG_SELF_TEST_TIMEOUT_MS 3000u
#define MAG_SELF_TEST_MIN_UT 1.5f
#define MAG_SELF_TEST_MAX_UT 50.0f

#define GRAVITY            9.80665f

static uint8_t s_accel_addr;
static uint8_t s_have_accel;
static uint8_t s_have_mag;
static uint8_t s_mag_addr = LIS2MDL_ADDR;
static stmdev_ctx_t s_lsm6dso_ctx;
static stmdev_ctx_t s_lis2mdl_ctx;
static uint8_t s_probe_log_seen;
static uint32_t s_probe_log_ms;

static int32_t imu_bus_write(void *handle, uint8_t reg,
                             const uint8_t *data, uint16_t len)
{
    uint8_t addr = *(uint8_t *)handle;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr << 1), reg,
                                               I2C_MEMADD_SIZE_8BIT,
                                               (uint8_t *)data, len, I2C_TIMEOUT_MS);

    if (status == HAL_OK) {
        return BSP_OK;
    }
    return (status == HAL_TIMEOUT) ? BSP_ETIMEOUT : BSP_EBUS;
}

static int i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr << 1), reg,
                                            I2C_MEMADD_SIZE_8BIT, buf, len,
                                            I2C_TIMEOUT_MS);

    if (st == HAL_OK) {
        return BSP_OK;
    }
    return (st == HAL_TIMEOUT) ? BSP_ETIMEOUT : BSP_EBUS;
}

static int32_t imu_bus_read(void *handle, uint8_t reg,
                            uint8_t *data, uint16_t len)
{
    return i2c_read_regs(*(uint8_t *)handle, reg, data, len);
}

static int32_t lis2mdl_bus_write(void *handle, uint8_t reg,
                                 const uint8_t *data, uint16_t len)
{
    return imu_bus_write(handle, (uint8_t)(reg | 0x80u), data, len);
}

static int32_t lis2mdl_bus_read(void *handle, uint8_t reg,
                                uint8_t *data, uint16_t len)
{
    return imu_bus_read(handle, (uint8_t)(reg | 0x80u), data, len);
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int bsp_imu_motion_init(void)
{
    uint8_t id = 0;
    uint8_t reset = 1;
    uint8_t found = 0;
    uint32_t reset_start;
    int probe_rc[2];
    uint8_t probe_id[2];
    uint32_t probe_error[2];
    int rc;

    s_have_accel = 0;
    s_have_mag = 0;
    s_lsm6dso_ctx.write_reg = imu_bus_write;
    s_lsm6dso_ctx.read_reg = imu_bus_read;
    s_lsm6dso_ctx.mdelay = HAL_Delay;
    s_lsm6dso_ctx.handle = &s_accel_addr;

    HAL_Delay(20u);

    /* LSM6DSO 的 SA0 可能接地也可能接电源，两个地址都试 */
    for (uint8_t addr = LSM6DSO_ADDR_A; addr <= LSM6DSO_ADDR_B; addr++) {
        uint8_t index = (uint8_t)(addr - LSM6DSO_ADDR_A);
        s_accel_addr = addr;
        id = 0u;
        probe_rc[index] = lsm6dso_device_id_get(&s_lsm6dso_ctx, &id);
        probe_id[index] = id;
        probe_error[index] = HAL_I2C_GetError(&hi2c1);
        if (probe_rc[index] == BSP_OK && id == LSM6DSO_ID) {
            found = 1;
            break;
        }
    }

    if (!found) {
        uint32_t now_ms = HAL_GetTick();
        if (!s_probe_log_seen ||
            (uint32_t)(now_ms - s_probe_log_ms) >= 5000u) {
            s_probe_log_seen = 1u;
            s_probe_log_ms = now_ms;
            for (uint8_t index = 0u; index < 2u; index++) {
                printf("IMU probe addr=0x%02X rc=%d id=0x%02X expected=0x%02X HAL=0x%08lX\r\n",
                    (unsigned int)(LSM6DSO_ADDR_A + index), probe_rc[index],
                    (unsigned int)probe_id[index], (unsigned int)LSM6DSO_ID,
                    (unsigned long)probe_error[index]);
            }
            printf("IMU bus PA15/SCL=%u PB7/SDA=%u\r\n",
                (unsigned int)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15),
                (unsigned int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));
        }
        return BSP_ENODEV;
    }

    rc = lsm6dso_reset_set(&s_lsm6dso_ctx, PROPERTY_ENABLE);
    if (rc != BSP_OK) {
        return rc;
    }
    reset_start = HAL_GetTick();
    while (reset != 0u) {
        rc = lsm6dso_reset_get(&s_lsm6dso_ctx, &reset);
        if (rc != BSP_OK) {
            return rc;
        }
        if (reset != 0u) {
            if ((uint32_t)(HAL_GetTick() - reset_start) >= IMU_RESET_TIMEOUT_MS) {
                return BSP_ETIMEOUT;
            }
            HAL_Delay(1u);
        }
    }

    rc = lsm6dso_i3c_disable_set(&s_lsm6dso_ctx, LSM6DSO_I3C_DISABLE);
    if (rc == BSP_OK) {
        rc = lsm6dso_block_data_update_set(&s_lsm6dso_ctx, PROPERTY_ENABLE);
    }
    if (rc == BSP_OK) {
        rc = lsm6dso_auto_increment_set(&s_lsm6dso_ctx, PROPERTY_ENABLE);
    }
    if (rc == BSP_OK) {
        rc = lsm6dso_xl_full_scale_set(&s_lsm6dso_ctx, LSM6DSO_2g);
    }
    if (rc == BSP_OK) {
        rc = lsm6dso_gy_full_scale_set(&s_lsm6dso_ctx, LSM6DSO_250dps);
    }
    if (rc == BSP_OK) {
        rc = lsm6dso_xl_data_rate_set(&s_lsm6dso_ctx, LSM6DSO_XL_ODR_104Hz);
    }
    if (rc == BSP_OK) {
        rc = lsm6dso_gy_data_rate_set(&s_lsm6dso_ctx, LSM6DSO_GY_ODR_104Hz);
    }
    if (rc != BSP_OK) {
        return rc;
    }
    s_have_accel = 1;

    return BSP_OK;
}

int bsp_imu_init(void)
{
    int rc = bsp_imu_motion_init();

    if (rc == BSP_OK) {
        (void)bsp_imu_mag_init();
    }
    return rc;
}

int bsp_imu_data_ready(void)
{
    lsm6dso_status_reg_t status;
    int rc;

    if (!s_have_accel) {
        return BSP_ENODEV;
    }
    rc = lsm6dso_status_reg_get(&s_lsm6dso_ctx, &status);
    if (rc != BSP_OK) {
        return rc;
    }
    return (status.xlda != 0u && status.gda != 0u) ? BSP_OK : BSP_EBUSY;
}

int bsp_imu_read_motion(bsp_imu_motion_t *out)
{
    uint8_t raw[12];
    bsp_imu_motion_t sample;
    int rc;

    if (out == NULL) {
        return BSP_EINVAL;
    }

    rc = bsp_imu_data_ready();
    if (rc != BSP_OK) {
        return rc;
    }

    rc = lsm6dso_read_reg(&s_lsm6dso_ctx, LSM6DSO_OUTX_L_G, raw,
                          (uint16_t)sizeof(raw));
    if (rc != BSP_OK) {
        return rc;
    }

    for (uint8_t axis = 0; axis < 3u; axis++) {
        sample.gyro_dps[axis] = lsm6dso_from_fs250_to_mdps(le16(&raw[axis * 2u])) / 1000.0f;
        sample.accel_mps2[axis] = lsm6dso_from_fs2_to_mg(le16(&raw[6u + axis * 2u])) / 1000.0f * GRAVITY;
    }
    sample.timestamp_ms = bsp_port_millis();
    *out = sample;
    return BSP_OK;
}

int bsp_imu_read_accel(float xyz[3])
{
    int16_t raw[3];
    int rc;

    if (!s_have_accel) {
        return BSP_ENODEV;
    }
    if (xyz == NULL) {
        return BSP_EINVAL;
    }

    rc = lsm6dso_acceleration_raw_get(&s_lsm6dso_ctx, raw);
    if (rc != BSP_OK) {
        return rc;
    }

    for (uint8_t axis = 0; axis < 3u; axis++) {
        xyz[axis] = lsm6dso_from_fs2_to_mg(raw[axis]) / 1000.0f * GRAVITY;
    }
    return BSP_OK;
}

int bsp_imu_read_gyro(float xyz[3])
{
    int16_t raw[3];
    int rc;

    if (!s_have_accel) {
        return BSP_ENODEV;
    }
    if (xyz == NULL) {
        return BSP_EINVAL;
    }

    rc = lsm6dso_angular_rate_raw_get(&s_lsm6dso_ctx, raw);
    if (rc != BSP_OK) {
        return rc;
    }

    for (uint8_t axis = 0; axis < 3u; axis++) {
        xyz[axis] = lsm6dso_from_fs250_to_mdps(raw[axis]) / 1000.0f;
    }
    return BSP_OK;
}

int bsp_imu_read_mag(float xyz[3])
{
    int16_t raw[3];
    int rc;

    if (!s_have_mag) {
        return BSP_ENODEV;
    }
    if (xyz == NULL) {
        return BSP_EINVAL;
    }

    rc = lis2mdl_magnetic_raw_get(&s_lis2mdl_ctx, raw);
    if (rc != BSP_OK) {
        return rc;
    }

    for (uint8_t axis = 0; axis < 3u; axis++) {
        xyz[axis] = lis2mdl_from_lsb_to_mgauss(raw[axis]) * 0.1f;
    }
    return BSP_OK;
}

int bsp_imu_mag_init(void)
{
    uint8_t id = 0;
    int rc;

    s_have_mag = 0;
    s_lis2mdl_ctx.write_reg = lis2mdl_bus_write;
    s_lis2mdl_ctx.read_reg = lis2mdl_bus_read;
    s_lis2mdl_ctx.mdelay = HAL_Delay;
    s_lis2mdl_ctx.handle = &s_mag_addr;

    HAL_Delay(20u);
    rc = lis2mdl_device_id_get(&s_lis2mdl_ctx, &id);
    if (rc != BSP_OK) {
        return rc;
    }
    if (id != LIS2MDL_ID) {
        return BSP_ENODEV;
    }

    rc = lis2mdl_sw_reset(&s_lis2mdl_ctx);
    if (rc != BSP_OK) {
        return (rc == BSP_EINVAL) ? BSP_ETIMEOUT : rc;
    }
    rc = lis2mdl_block_data_update_set(&s_lis2mdl_ctx, PROPERTY_ENABLE);
    if (rc == BSP_OK) {
        rc = lis2mdl_data_format_set(&s_lis2mdl_ctx, LIS2MDL_LSB_AT_LOW_ADD);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_power_mode_set(&s_lis2mdl_ctx, LIS2MDL_HIGH_RESOLUTION);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_data_rate_set(&s_lis2mdl_ctx, LIS2MDL_ODR_100Hz);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_set_rst_mode_set(&s_lis2mdl_ctx, LIS2MDL_SENS_OFF_CANC_EVERY_ODR);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_offset_temp_comp_set(&s_lis2mdl_ctx, PROPERTY_ENABLE);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_operating_mode_set(&s_lis2mdl_ctx, LIS2MDL_CONTINUOUS_MODE);
    }
    if (rc != BSP_OK) {
        return rc;
    }

    s_have_mag = 1;
    return BSP_OK;
}

int bsp_imu_mag_set_offset_cancellation(uint8_t enabled)
{
    uint8_t cfg[3];
    int rc;

    if (enabled > 1u) {
        return BSP_EINVAL;
    }
    if (!s_have_mag) {
        return BSP_ENODEV;
    }
    rc = lis2mdl_self_test_set(&s_lis2mdl_ctx, PROPERTY_DISABLE);
    if (rc == BSP_OK) {
        rc = lis2mdl_operating_mode_set(&s_lis2mdl_ctx, LIS2MDL_POWER_DOWN);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_set_rst_mode_set(&s_lis2mdl_ctx,
                                     enabled ? LIS2MDL_SENS_OFF_CANC_EVERY_ODR
                                             : LIS2MDL_SET_SENS_ODR_DIV_63);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_operating_mode_set(&s_lis2mdl_ctx, LIS2MDL_CONTINUOUS_MODE);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_read_reg(&s_lis2mdl_ctx, LIS2MDL_CFG_REG_A, cfg, 3u);
    }
    if (rc == BSP_OK && ((cfg[0] & 0x03u) != 0u ||
                        (cfg[1] & 0x06u) != (enabled ? 0x02u : 0x00u) ||
                        (cfg[2] & 0x02u) != 0u)) {
        rc = BSP_EBUS;
    }
    if (rc != BSP_OK) {
        s_have_mag = 0;
    }
    return rc;
}

int bsp_imu_mag_data_ready(void)
{
    uint8_t ready = 0;
    int rc;

    if (!s_have_mag) {
        return BSP_ENODEV;
    }
    rc = lis2mdl_mag_data_ready_get(&s_lis2mdl_ctx, &ready);
    if (rc != BSP_OK) {
        return rc;
    }
    return (ready != 0u) ? BSP_OK : BSP_EBUSY;
}

int bsp_imu_read_magnetic(bsp_imu_magnetic_t *out)
{
    bsp_imu_magnetic_t sample;
    int rc;

    if (out == NULL) {
        return BSP_EINVAL;
    }
    rc = bsp_imu_mag_data_ready();
    if (rc != BSP_OK) {
        return rc;
    }
    rc = lis2mdl_magnetic_raw_get(&s_lis2mdl_ctx, sample.raw);
    if (rc != BSP_OK) {
        return rc;
    }
    for (uint8_t axis = 0; axis < 3u; axis++) {
        sample.mag_ut[axis] = lis2mdl_from_lsb_to_mgauss(sample.raw[axis]) * 0.1f;
    }
    sample.timestamp_ms = bsp_port_millis();
    *out = sample;
    return BSP_OK;
}

int bsp_imu_mag_diagnostics(bsp_imu_mag_diagnostics_t *out)
{
    bsp_imu_mag_diagnostics_t diagnostic;
    uint8_t raw_bytes[6];
    int rc;

    if (out == NULL) {
        return BSP_EINVAL;
    }
    if (s_lis2mdl_ctx.handle == NULL) {
        return BSP_ENODEV;
    }
    rc = lis2mdl_device_id_get(&s_lis2mdl_ctx, &diagnostic.who_am_i);
    if (rc == BSP_OK) {
        rc = lis2mdl_read_reg(&s_lis2mdl_ctx, LIS2MDL_CFG_REG_A, diagnostic.cfg, 3u);
    }
    for (uint8_t index = 0; index < 3u && rc == BSP_OK; index++) {
        rc = i2c_read_regs(s_mag_addr, (uint8_t)(LIS2MDL_CFG_REG_A + index),
                           &diagnostic.cfg_single[index], 1u);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_mag_user_offset_get(&s_lis2mdl_ctx, diagnostic.offset);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_read_reg(&s_lis2mdl_ctx, LIS2MDL_STATUS_REG, &diagnostic.status, 1u);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_magnetic_raw_get(&s_lis2mdl_ctx, diagnostic.raw_burst);
    }
    for (uint8_t index = 0; index < 6u && rc == BSP_OK; index++) {
        rc = i2c_read_regs(s_mag_addr, (uint8_t)(LIS2MDL_OUTX_L_REG + index),
                           &raw_bytes[index], 1u);
    }
    if (rc != BSP_OK) {
        return rc;
    }
    for (uint8_t axis = 0; axis < 3u; axis++) {
        diagnostic.raw_single[axis] = le16(&raw_bytes[axis * 2u]);
    }
    *out = diagnostic;
    return BSP_OK;
}

static int mag_self_test_sample(int16_t raw[3], uint32_t started_ms)
{
    uint8_t ready;
    int rc;

    for (;;) {
        if ((uint32_t)(bsp_port_millis() - started_ms) >= MAG_SELF_TEST_TIMEOUT_MS) {
            return BSP_ETIMEOUT;
        }
        rc = lis2mdl_mag_data_ready_get(&s_lis2mdl_ctx, &ready);
        if (rc != BSP_OK) {
            return rc;
        }
        if (ready != 0u) {
            return lis2mdl_magnetic_raw_get(&s_lis2mdl_ctx, raw);
        }
        bsp_port_delay_ms(1u);
    }
}

static int mag_self_test_average(float mean_ut[3], uint32_t started_ms)
{
    int16_t raw[3];
    int rc = mag_self_test_sample(raw, started_ms);

    if (rc != BSP_OK) {
        return rc;
    }
    for (uint8_t sample_index = 0; sample_index < MAG_SELF_TEST_SAMPLES; sample_index++) {
        rc = mag_self_test_sample(raw, started_ms);
        if (rc != BSP_OK) {
            return rc;
        }
        for (uint8_t axis = 0; axis < 3u; axis++) {
            mean_ut[axis] += lis2mdl_from_lsb_to_mgauss(raw[axis]) * 0.1f;
        }
    }
    for (uint8_t axis = 0; axis < 3u; axis++) {
        mean_ut[axis] /= (float)MAG_SELF_TEST_SAMPLES;
    }
    return BSP_OK;
}

int bsp_imu_mag_self_test(bsp_imu_mag_self_test_t *out)
{
    bsp_imu_mag_self_test_t result = {0};
    uint8_t saved_cfg[3];
    uint8_t test_cfg[3] = {0x8Cu, 0x00u, 0x10u};
    uint8_t restore_cfg_c;
    uint8_t readback;
    int16_t discarded[3];
    uint32_t started_ms;
    int rc;
    int restore_rc;

    if (out == NULL) {
        return BSP_EINVAL;
    }
    *out = result;
    if (!s_have_mag) {
        return BSP_ENODEV;
    }
    for (uint8_t index = 0; index < 3u; index++) {
        rc = i2c_read_regs(s_mag_addr, (uint8_t)(LIS2MDL_CFG_REG_A + index),
                           &saved_cfg[index], 1u);
        if (rc != BSP_OK) {
            return rc;
        }
    }
    started_ms = bsp_port_millis();
    rc = lis2mdl_write_reg(&s_lis2mdl_ctx, LIS2MDL_CFG_REG_A, test_cfg, 3u);
    for (uint8_t index = 0; index < 3u && rc == BSP_OK; index++) {
        rc = i2c_read_regs(s_mag_addr, (uint8_t)(LIS2MDL_CFG_REG_A + index), &readback, 1u);
        if (rc == BSP_OK && readback != test_cfg[index]) {
            rc = BSP_EBUS;
        }
    }
    if (rc == BSP_OK) {
        bsp_port_delay_ms(20u);
        rc = mag_self_test_average(result.baseline_ut, started_ms);
    }
    if (rc == BSP_OK) {
        rc = lis2mdl_self_test_set(&s_lis2mdl_ctx, PROPERTY_ENABLE);
    }
    if (rc == BSP_OK) {
        bsp_port_delay_ms(60u);
        rc = mag_self_test_average(result.stimulated_ut, started_ms);
    }
    if (rc == BSP_OK) {
        result.passed = 1;
        for (uint8_t axis = 0; axis < 3u; axis++) {
            float delta = result.stimulated_ut[axis] - result.baseline_ut[axis];
            result.delta_ut[axis] = (delta < 0.0f) ? -delta : delta;
            if (result.delta_ut[axis] < MAG_SELF_TEST_MIN_UT ||
                result.delta_ut[axis] > MAG_SELF_TEST_MAX_UT) {
                result.passed = 0;
            }
        }
    }

    restore_cfg_c = (uint8_t)(saved_cfg[2] & ~0x02u);
    result.restore_rc = lis2mdl_write_reg(&s_lis2mdl_ctx, LIS2MDL_CFG_REG_C, &restore_cfg_c, 1u);
    restore_rc = lis2mdl_write_reg(&s_lis2mdl_ctx, LIS2MDL_CFG_REG_B, &saved_cfg[1], 1u);
    if (result.restore_rc == BSP_OK) {
        result.restore_rc = restore_rc;
    }
    restore_rc = lis2mdl_write_reg(&s_lis2mdl_ctx, LIS2MDL_CFG_REG_A, &saved_cfg[0], 1u);
    if (result.restore_rc == BSP_OK) {
        result.restore_rc = restore_rc;
    }
    for (uint8_t index = 0; index < 3u && result.restore_rc == BSP_OK; index++) {
        uint8_t expected = (index == 2u) ? restore_cfg_c : saved_cfg[index];
        result.restore_rc = i2c_read_regs(s_mag_addr,
                                         (uint8_t)(LIS2MDL_CFG_REG_A + index), &readback, 1u);
        if (result.restore_rc == BSP_OK && readback != expected) {
            result.restore_rc = BSP_EBUS;
        }
    }
    if (result.restore_rc == BSP_OK) {
        bsp_port_delay_ms(20u);
        result.restore_rc = lis2mdl_magnetic_raw_get(&s_lis2mdl_ctx, discarded);
    }
    if (result.restore_rc != BSP_OK) {
        s_have_mag = 0;
        result.passed = 0;
    }
    *out = result;
    return (result.restore_rc != BSP_OK) ? result.restore_rc : rc;
}

int bsp_imu_read(bsp_imu_sample_t *out)
{
    int16_t temperature_raw;
    int rc;

    if (out == NULL) {
        return BSP_EINVAL;
    }
    if (!s_have_accel) {
        return BSP_ENODEV;
    }

    rc = bsp_imu_read_accel(out->accel_mps2);
    if (rc == BSP_OK) {
        rc = bsp_imu_read_gyro(out->gyro_dps);
    }
    if (rc != BSP_OK) {
        return rc;
    }

    if (s_have_mag) {
        rc = bsp_imu_read_mag(out->mag_ut);
        if (rc != BSP_OK) {
            return rc;
        }
    } else {
        out->mag_ut[0] = 0.0f;
        out->mag_ut[1] = 0.0f;
        out->mag_ut[2] = 0.0f;
    }

    if (lsm6dso_temperature_raw_get(&s_lsm6dso_ctx, &temperature_raw) == BSP_OK) {
        out->temp_c = lsm6dso_from_lsb_to_celsius(temperature_raw);
    } else {
        out->temp_c = 0.0f;
    }

    return BSP_OK;
}
