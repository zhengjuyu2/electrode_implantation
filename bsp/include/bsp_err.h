/**
 * @file    bsp_err.h
 * @brief   BSP 统一返回码。0 成功、负值失败，形状与 esp_err_t 一致，便于逐行搬运旧调用点。
 */
#ifndef BSP_ERR_H
#define BSP_ERR_H

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_OK            0   /* 成功 */
#define BSP_EINVAL       -1   /* 参数非法 */
#define BSP_ENODEV       -2   /* 器件无应答 / ID 不符 */
#define BSP_EBUS         -3   /* 总线错误（SPI/I2C/CAN） */
#define BSP_ETIMEOUT     -4   /* 超时 */
#define BSP_EBUSY        -5   /* 忙 / 缓冲满 / 总线被占 */
#define BSP_ENOTSUP      -6   /* 该平台未实现（占位模块） */

#ifdef __cplusplus
}
#endif

#endif /* BSP_ERR_H */
