/**
 * @file    icm45686.h
 * @brief   ICM-45686 陀螺仪 软件 SPI (Z 轴角速度 + Yaw 积分)
 *
 * 引脚分配 (MSPM0G3507, 软件 GPIO 模拟 SPI):
 *   PB2 = SCK  (推挽输出)
 *   PB3 = MOSI (推挽输出)
 *   PB4 = CS   (推挽输出, 手动控制)
 *   PB5 = MISO (输入 + 上拉)
 *
 * ★ 软件 SPI, 模式 3 (CPOL=1 CPHA=1), ~2MHz
 */

#ifndef __ICM45686_H__
#define __ICM45686_H__

#include "system.h"

/*=========================================================================
 * 引脚定义 — 软件 GPIO 模拟 SPI, 全用 PORTB
 *=======================================================================*/
#define ICM_CS_PORT              GPIOB
#define ICM_CS_PIN               DL_GPIO_PIN_4
#define ICM_SCK_PORT             GPIOB
#define ICM_SCK_PIN              DL_GPIO_PIN_2
#define ICM_MOSI_PORT            GPIOB
#define ICM_MOSI_PIN             DL_GPIO_PIN_3
#define ICM_MISO_PORT            GPIOB
#define ICM_MISO_PIN             DL_GPIO_PIN_5

/*=========================================================================
 * ICM-45686 寄存器 (核对自 TDK 官方驱动 motion.mcu.icm45686.driver)
 *=======================================================================*/
#define ICM_REG_WHO_AM_I                0x72    /* 期望值 0xE9 */
#define ICM_REG_PWR_MGMT0               0x10    /* [gyro_mode/accel_mode] */
#define ICM_REG_GYRO_CONFIG0            0x1C    /* 低4位=ODR, 高4位=FS_SEL (核对自官方 regmap) */
#define ICM_REG_ACCEL_CONFIG0           0x1B
#define ICM_REG_GYRO_DATA_X1_UI         0x06    /* X 轴高字节 (burst 读起点) */
#define ICM_REG_GYRO_DATA_X0_UI         0x07    /* X 轴低字节 */
#define ICM_REG_GYRO_DATA_Z1_UI         0x0A    /* Z 轴高字节 */
#define ICM_REG_GYRO_DATA_Z0_UI         0x0B    /* Z 轴低字节 */
#define ICM_REG_TEMP_DATA1_UI           0x0C    /* 温度高字节 */
#define ICM_REG_TEMP_DATA0_UI           0x0D    /* 温度低字节 */
#define ICM_REG_MISC2                   0x7F    /* bit0=soft_rst, 写1触发软复位 */

/* PWR_MGMT0 模式 */
#define ICM_GYRO_MODE_LN                0x03    /* 低噪声 (正常工作) */
#define ICM_ACCEL_MODE_OFF              0x00

/* GYRO_CONFIG0 寄存器布局 (核对自官方 inv_imu_regmap_le.h):
 *   低4位 (bit0-3) = gyro_odr       (小端位域)
 *   高4位 (bit4-7) = gyro_ui_fs_sel
 * ★ ICM45686 与 ICM42688 不同: ODR 在低4位, FS_SEL 在高4位 (42688 反过来) */
#define ICM_GYRO_FS_250DPS              0x04    /* 高4位: ±250 dps  (值越大→量程越小) */
#define ICM_GYRO_FS_500DPS              0x03
#define ICM_GYRO_FS_1000DPS             0x02
#define ICM_GYRO_FS_2000DPS             0x01

/* GYRO_CONFIG0 低4位: ODR (输出速率, 值越小越快) */
#define ICM_GYRO_ODR_200HZ              0x08    /* 低4位: 200 Hz */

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
 * Yaw 积分 (单位: centidegree, 1°=100), 由主循环每 5ms 调用累加。
 * 内部含: 动态零偏跟踪 (治温漂) + 积分死区 (治静止漂移), 移植自 MPU6050 进阶版。
 * 返回 int16 截断值 (±327.67°); 大范围用 icm45686_get_yaw_cd() 取 int32 原值。
 * 例: 返回 9000 = +90.00°, -4500 = -45.00°
 */
int16_t icm45686_get_yaw(void);

/**
 * 取 yaw 积分 int32 原值 (centidegree, 不截断, ±2100万°不溢出)
 */
int32_t icm45686_get_yaw_cd(void);

/**
 * 清零 Yaw 积分
 */
void icm45686_reset_yaw(void);

/**
 * ★ 诊断用: 同时返回 Z 轴高低字节 (分别单字节读) + burst 拼接值。
 *   - *hi_byte / *lo_byte: 两次独立 SPI 事务读的 0x0A / 0x0B
 *   - 返回值: 一次 burst 读拼出的 raw (大端)
 *   对比三者可定位: 字节序、撕裂、量程。诊断完可删除。
 */
int16_t icm45686_diag_read_z(uint8_t *hi_byte, uint8_t *lo_byte);

/**
 * ★ 诊断用: 公开版寄存器读。
 */
uint8_t icm45686_read_reg_pub(uint8_t reg);

/**
 * ★ 诊断用: 取当前 Z 轴零偏 (开机校准值, LSB, int32 避免溢出)。
 */
int32_t icm45686_diag_get_bias(void);

/*=========================================================================
 * ★ ICM 独立测试诊断 API
 *=======================================================================*/

/**
 * @brief Burst 读: CS 全程低电平, 从 reg 开始连续读 len 字节
 * @param reg  起始寄存器地址 (未设 bit7, 内部会设)
 * @param buf  输出缓冲区
 * @param len  读取字节数
 */
void icm45686_read_regs(uint8_t reg, uint8_t *buf, uint8_t len);

/**
 * @brief Burst 读三轴陀螺原始数据 (GYRO_DATA_X1_UI~GYRO_DATA_Z0_UI, 6字节)
 *        一次 SPI 事务原子读取, 无撕裂。
 */
void icm45686_read_gyro_xyz(int16_t *gx, int16_t *gy, int16_t *gz);

/**
 * @brief 读取芯片温度 (摄氏度)
 */
float icm45686_read_temp_c(void);

/**
 * @brief 取当前 Z 轴零偏 (开机校准值)
 */
int16_t icm45686_get_bias_z(void);

/**
 * @brief SPI 通信质量: 连续读 WHO_AM_I count 次, 返回错误次数
 *        err=0 通信完美, err>0 有偶尔位错误。
 */
uint8_t icm45686_spi_noise_test(uint8_t count);

/**
 * @brief 公开版单寄存器读 (供主循环回读验证配置)
 */
uint8_t icm45686_read_reg(uint8_t reg);

#endif /* __ICM45686_H__ */
