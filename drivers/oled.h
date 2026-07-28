/**
 * @file    oled.h
 * @brief   SSD1306 OLED 硬件 I2C (SysConfig 实例 I2C_0: SDA=PA10, SCL=PA11, 400kHz)
 *          外设初始化由 SYSCFG_DL_init() 完成，本驱动只负责 SSD1306 命令/数据收发。
 */

#ifndef __OLED_H__
#define __OLED_H__

#include "system.h"

/* SSD1306 7位从机地址 (0x3C)；硬件 I2C 控制器左移后填 TXFIFO */
#define OLED_ADDR               0x3C

/*=== OLED 显示 ===*/
void oled_init(void);
void oled_clear(void);
void oled_show_string(uint8_t page, uint8_t col, const char *str);
void oled_show_char(uint8_t page, uint8_t col, char ch);

/* 开/关显示（诊断用：闪烁可肉眼确认 OLED 受控）*/
void oled_display_on(void);
void oled_display_off(void);

#endif
