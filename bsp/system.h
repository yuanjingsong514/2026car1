/**
 * @file    system.h
 * @brief   系统定义 — 所有引脚、定时器、全局变量
 *
 * GPIO 全部由 SysConfig 管理 (ti_msp_dl_config.h)
 * PWM 由 SysConfig 管理 (MotorPWM_Left=TIMG6 PA29, MotorPWM_Right=TIMG8 PA7)
 * 编码器中断 + 控制定时器手动配置
 */

#ifndef __SYSTEM_H__
#define __SYSTEM_H__

#include "ti_msp_dl_config.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * PWM 参数 (SysConfig: Period=1600, 20kHz, Edge-aligned, INIT_VAL_LOW)
 *
 * INIT_VAL_LOW 下占空比计算:
 *   CC=1600 → 0% duty,  CC=0 → 100% duty
 *   因此实际 CC = PERIOD - (speed * PERIOD / MAX)
 *===========================================================================*/
#define MOTOR_PWM_PERIOD        1600
#define MOTOR_PWM_MAX           1000
#define MOTOR_DEADBAND          50

/*===========================================================================
 * 控制定时器 — TIMG12 (手动配置, 5ms=200Hz)
 *===========================================================================*/
#define CONTROL_TIMER           TIMG12
#define CONTROL_TIMER_IRQn      TIMG12_INT_IRQn
#define CONTROL_TIMER_IIDX      DL_TIMER_IIDX_ZERO

/*===========================================================================
 * 全局变量
 *===========================================================================*/
extern volatile int32_t  g_enc_left_count;
extern volatile int32_t  g_enc_right_count;

/* 循迹遥测变量 (line_track.c 更新, main.c 读取用于串口/OLED 显示) */
extern volatile int16_t  g_telem_pos;
extern volatile int16_t  g_telem_left;
extern volatile int16_t  g_telem_right;

/*===========================================================================
 * 接收端行缓冲 (RX_DISPLAY_MODE 用)
 *   UART1 RX 收到的字节由 sensor_feed_byte 累积成一行, 遇 \n 结束。
 *   g_rx_line_ready=1 表示 g_rx_line 有新的一行可显示, main 读取后清零。
 *
 * ★ RX_DISPLAY_MODE 编译开关 (改这里切换发送端/接收端角色):
 *     0 = 发送端 / 循迹模式 (默认, 不动现有行为)
 *     1 = 接收端: UART1 只收一行字符串显示到 OLED, 不跑传感器/循迹
 *===========================================================================*/
#define RX_DISPLAY_MODE         1       /* 1=接收端, 0=发送端/循迹 */

#define RX_LINE_MAX             32      /* 单行最大长度 (含末尾 \0) */
extern volatile char     g_rx_line[RX_LINE_MAX];
extern volatile uint8_t  g_rx_line_ready;

/*===========================================================================
 * 函数声明
 *===========================================================================*/
void encoder_interrupt_init(void);
void control_timer_init(void);

#endif /* __SYSTEM_H__ */
