/**
 * @file    system.h
 * @brief   系统定义 — 全局变量 + 编译模式
 *
 * GPIO 全部由 SysConfig 管理 (ti_msp_dl_config.h)
 * PWM (电机+舵机) 由 SysConfig 管理
 * 编码器中断由 SysConfig GPIO 中断 + encoder.c GROUP1_IRQHandler 处理
 */

#ifndef __SYSTEM_H__
#define __SYSTEM_H__

#include "ti_msp_dl_config.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * CPU 主频
 *===========================================================================*/
#define CPUCLK_FREQ             32000000

/*===========================================================================
 * 全局变量 — 编码器累计脉冲（uart_pid.c 遥测用）
 *===========================================================================*/
extern volatile int32_t  g_enc_left_count;
extern volatile int32_t  g_enc_right_count;

/* 循迹遥测变量 (line_track.c 更新, main.c 读取用于串口/OLED 显示) */
extern volatile int16_t  g_telem_pos;
extern volatile int16_t  g_telem_left;
extern volatile int16_t  g_telem_right;

/*===========================================================================
 * 接收端行缓冲 (RX_DISPLAY_MODE 用)
 *   0 = 发送端 / 循迹模式（默认）
 *   1 = 接收端
 *===========================================================================*/
#define RX_DISPLAY_MODE         0       /* 默认循迹模式 */

#define RX_LINE_MAX             32
extern volatile char     g_rx_line[RX_LINE_MAX];
extern volatile uint8_t  g_rx_line_ready;

#endif /* __SYSTEM_H__ */
