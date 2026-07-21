/**
 * @file    mpu6050.h
 * @brief   MPU6050 陀螺仪 独立软件 I2C (PA8=SDA, PA9=SCL)
 */

#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "system.h"

#define MPU_SDA_PORT            GPIOA
#define MPU_SDA_PIN             DL_GPIO_PIN_8
#define MPU_SCL_PORT            GPIOA
#define MPU_SCL_PIN             DL_GPIO_PIN_9
#define MPU6050_ADDR            0x68

/* 基础读写 */
void    mpu6050_init(void);
int16_t mpu6050_read_gyro_z(void);   /* 去零偏后的 Z 轴角速度 (LSB) */
int16_t mpu6050_get_bias(void);           /* 读校准零偏 (诊断用) */

/*===========================================================================
 * Yaw 积分 API (Z 轴偏航角)
 *
 *   mpu6050_yaw_update() 每 5ms 调一次, 把角速度积成角度。
 *   单位: 度 (float, 实际角度不放大, 1.5°=1.5)。
 *
 *   ★ 标定: YAW_LSB_PER_DEG=2000 (实测精确 90°=90.0),
 *     符号 CCW+ / CW-, 死区 20 LSB。详见 mpu6050.c 注释。
 *===========================================================================*/
void    mpu6050_yaw_update(void);        /* 每 5ms 调: 积分 yaw            */
float   mpu6050_get_yaw(void);           /* 读当前 yaw (度 float)          */
int16_t mpu6050_get_rate(void);          /* 读滤波后角速度 (LSB, 微分项用)  */
void    mpu6050_lock_yaw(void);          /* 锁定当前航向                   */
float   mpu6050_get_locked_yaw(void);    /* 读锁定航向 (度)                */
void    mpu6050_reset_yaw(void);         /* 清零 yaw (调试用)              */
void    mpu6050_set_yaw(float deg);      /* 直接设置 yaw (动态校准用)       */

#endif