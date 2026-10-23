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

#define LSM6DSO_ADDR_A     0x6Au
#define LSM6DSO_ADDR_B     0x6Bu
#define LIS2MDL_ADDR       0x1Eu
#define I2C_TIMEOUT_MS     10u
#define IMU_RESET_TIMEOUT_MS 100u

#define LIS2MDL_WHO_AM_I   0x4Fu
#define LIS2MDL_ID         0x40u
#define LIS2MDL_CFG_A      0x60u
#define LIS2MDL_CFG_C      0x62u
#define LIS2MDL_OUTX_L     0x68u

/* CFG_REG_A = 0x8C：温度补偿、100 Hz、连续测量；CFG_REG_C = 0x10：BDU */
#define LIS2MDL_CFG_A_VAL  0x8Cu
#define LIS2MDL_CFG_C_VAL  0x10u

#define MAG_UT_PER_LSB     0.15f
#define GRAVITY            9.80665f

static uint8_t s_accel_addr;
static uint8_t s_have_accel;
static uint8_t s_have_mag;
static stmdev_ctx_t s_lsm6dso_ctx;

static int32_t lsm6dso_bus_write(void *handle, uint8_t reg,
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

static int i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr << 1), reg,
                                             I2C_MEMADD_SIZE_8BIT, &val, 1u,
                                             I2C_TIMEOUT_MS);

    if (st == HAL_OK) {
        return BSP_OK;
    }
    return (st == HAL_TIMEOUT) ? BSP_ETIMEOUT : BSP_EBUS;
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

static int32_t lsm6dso_bus_read(void *handle, uint8_t reg,
                              uint8_t *data, uint16_t len)
{
    return i2c_read_regs(*(uint8_t *)handle, reg, data, len);
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int bsp_imu_init(void)
{
    uint8_t id = 0;
    uint8_t reset = 1;
    uint8_t found = 0;
    uint32_t reset_start;
    int rc;

    s_have_accel = 0;
    s_have_mag = 0;
    s_lsm6dso_ctx.write_reg = lsm6dso_bus_write;
    s_lsm6dso_ctx.read_reg = lsm6dso_bus_read;
    s_lsm6dso_ctx.mdelay = HAL_Delay;
    s_lsm6dso_ctx.handle = &s_accel_addr;

    HAL_Delay(20u);

    /* LSM6DSO 的 SA0 可能接地也可能接电源，两个地址都试 */
    for (uint8_t addr = LSM6DSO_ADDR_A; addr <= LSM6DSO_ADDR_B; addr++) {
        s_accel_addr = addr;
        if (lsm6dso_device_id_get(&s_lsm6dso_ctx, &id) == BSP_OK && id == LSM6DSO_ID) {
            found = 1;
            break;
        }
    }

    if (!found) {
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

    /* 磁力计是可选件：不在也不影响六轴 */
    if (i2c_read_regs(LIS2MDL_ADDR, LIS2MDL_WHO_AM_I, &id, 1u) == BSP_OK && id == LIS2MDL_ID) {
        if (i2c_write_reg(LIS2MDL_ADDR, LIS2MDL_CFG_C, LIS2MDL_CFG_C_VAL) == BSP_OK &&
            i2c_write_reg(LIS2MDL_ADDR, LIS2MDL_CFG_A, LIS2MDL_CFG_A_VAL) == BSP_OK) {
            s_have_mag = 1;
        }
    }

    return BSP_OK;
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
    uint8_t buf[6];
    int rc;

    if (!s_have_mag) {
        return BSP_ENODEV;
    }
    if (xyz == NULL) {
        return BSP_EINVAL;
    }

    rc = i2c_read_regs(LIS2MDL_ADDR, LIS2MDL_OUTX_L, buf, 6u);
    if (rc != BSP_OK) {
        return rc;
    }

    for (int i = 0; i < 3; i++) {
        xyz[i] = (float)le16(&buf[i * 2]) * MAG_UT_PER_LSB;
    }
    return BSP_OK;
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
