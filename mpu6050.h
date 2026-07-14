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

void mpu6050_init(void);
int16_t mpu6050_read_gyro_z(void);

#endif
