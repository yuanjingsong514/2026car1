/**
 * @file    oled.h
 * @brief   SSD1306 OLED 软件 I2C (PA10=SDA, PA11=SCL)
 *          不占硬件 I2C，不和 UART 冲突
 */

#ifndef __OLED_H__
#define __OLED_H__

#include "system.h"

#define OLED_SDA_PORT           GPIOA
#define OLED_SDA_PIN            DL_GPIO_PIN_10
#define OLED_SCL_PORT           GPIOA
#define OLED_SCL_PIN            DL_GPIO_PIN_11
#define OLED_ADDR               0x3C

/*=== OLED 显示 ===*/
void oled_init(void);
void oled_clear(void);
void oled_show_string(uint8_t page, uint8_t col, const char *str);
void oled_show_char(uint8_t page, uint8_t col, char ch);

/*=== 共享软件 I2C (MPU6050 也用) ===*/
void i2c_sw_start(void);
void i2c_sw_stop(void);
uint8_t i2c_sw_write(uint8_t data);
uint8_t i2c_sw_read(uint8_t ack);

#endif
