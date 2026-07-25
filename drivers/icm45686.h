/**
 * @file    icm45686.h
 * @brief   ICM-45686 陀螺仪 软件 SPI (Z 轴角速度 + Yaw 积分)
 *
 * 引脚分配 (LQFP-64, 均在 PORTA):
 *   PA2 = CS   (推挽输出)
 *   PA3 = SCK  (推挽输出)
 *   PA4 = MOSI (推挽输出)
 *   PA5 = MISO (输入, 内部上拉)
 *
 * SPI: Mode 0 (CPOL=0, CPHA=0), MSB first
 *      读寄存器: 首字节 = (reg | 0x80)
 *      写寄存器: 首字节 = (reg & 0x7F)
 *
 * 替换原 mpu6050 模块, 保持接口风格一致 (init + read_gyro_z),
 * 额外提供 Yaw 积分 (0.1°/LSB) 供后续 gap/方向修正使用。
 */

#ifndef __ICM45686_H__
#define __ICM45686_H__

#include "system.h"

/*=========================================================================
 * 引脚定义 — 由 SysConfig (empty.syscfg 的 ICM_CS/SCK/MOSI/MISO 实例) 生成
 *
 *   PB2 = CS   (推挽输出)
 *   PB3 = SCK  (推挽输出)
 *   PB4 = MOSI (推挽输出)
 *   PB5 = MISO (输入, 内部上拉)
 *
 * ★ PA2-5 区域被天梦星板载资源(HFXT 晶振在 PA5/6)占用, 故改用 PB2-5。
 *   PINCM 值由 SysConfig 权威生成 (PB2=15/PB3=16/PB4=17/PB5=18), 不再硬编码。
 *
 *   SysConfig 生成的宏名: PORT 用 <实例>_PORT (如 ICM_CS_PORT),
 *   PIN/IOMUX 用 <实例>_<引脚名>_PIN/_IOMUX (如 ICM_CS_PIN_CS_PIN)。
 *   下面仅把驱动内部惯用的 _PIN / _PINCM 别名接到生成的宏上。
 *=======================================================================*/
#define ICM_CS_PIN              ICM_CS_PIN_CS_PIN
#define ICM_CS_PINCM            ICM_CS_PIN_CS_IOMUX

#define ICM_SCK_PIN             ICM_SCK_PIN_SCK_PIN
#define ICM_SCK_PINCM           ICM_SCK_PIN_SCK_IOMUX

#define ICM_MOSI_PIN            ICM_MOSI_PIN_MOSI_PIN
#define ICM_MOSI_PINCM          ICM_MOSI_PIN_MOSI_IOMUX

#define ICM_MISO_PIN            ICM_MISO_PIN_MISO_PIN
#define ICM_MISO_PINCM          ICM_MISO_PIN_MISO_IOMUX

/*=========================================================================
 * ICM-45686 寄存器 (核对自 TDK 官方驱动 motion.mcu.icm45686.driver)
 *=======================================================================*/
#define ICM_REG_WHO_AM_I                0x72    /* 期望值 0xE9 */
#define ICM_REG_PWR_MGMT0               0x10    /* [gyro_mode/accel_mode] */
#define ICM_REG_GYRO_CONFIG0            0x1C    /* 低4位=ODR, 高4位=FS_SEL (核对自官方 regmap) */
#define ICM_REG_ACCEL_CONFIG0           0x1B
#define ICM_REG_GYRO_DATA_Z1_UI         0x0A    /* Z 轴高字节 */
#define ICM_REG_GYRO_DATA_Z0_UI         0x0B    /* Z 轴低字节 */

/* PWR_MGMT0 模式 */
#define ICM_GYRO_MODE_LN                0x03    /* 低噪声 (正常工作) */
#define ICM_ACCEL_MODE_OFF              0x00

/* GYRO_CONFIG0 高4位: FS_SEL (量程, 值越大量程越小) */
#define ICM_GYRO_FS_250DPS              0x04
#define ICM_GYRO_FS_500DPS              0x03
#define ICM_GYRO_FS_1000DPS             0x02
#define ICM_GYRO_FS_2000DPS             0x01

/* GYRO_CONFIG0 低4位: ODR (输出速率, 值越小越快) */
#define ICM_GYRO_ODR_200HZ              0x08

/* 当前量程: ±250 dps → 灵敏度 131 LSB/(°/s) */
#define ICM_GYRO_SENSITIVITY            131

#define ICM_WHO_AM_I_EXPECTED           0xE9

/*=========================================================================
 * 公开 API
 *=======================================================================*/

/**
 * 初始化 ICM-45686 (软件 SPI + WHO_AM_I 自检 + 寄存器配置 + Z 轴零偏校准)
 * 小车必须保持静止直到返回。
 * @return true=自检通过(WHO_AM_I=0xE9)并完成配置; false=未响应(串口打印 ICM ERR:xx)
 */
bool icm45686_init(void);

/**
 * 读 Z 轴角速度 (去零偏, 原始 LSB, ±250dps 下 131 LSB = 1°/s)
 */
int16_t icm45686_read_gyro_z(void);

/**
 * 读 Z 轴原始角速度 (未去零偏, LSB) — 供 OLED 观察原始读数/零偏
 */
int16_t icm45686_read_gyro_z_raw(void);

/**
 * 取上次 WHO_AM_I 读数 (诊断用, 0xE9=正常, 其他=异常值)
 */
uint8_t icm45686_get_last_whoami(void);

/**
 * Yaw 积分 (单位: 0.1°), 由主循环周期调用累加。
 * 例: 返回 900 表示 +90.0°, -450 表示 -45.0°
 */
int16_t icm45686_get_yaw(void);

/**
 * 清零 Yaw 积分
 */
void icm45686_reset_yaw(void);

#endif /* __ICM45686_H__ */
