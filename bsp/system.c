/**
 * @file    system.c
 * @brief   全局变量定义
 *
 * 编码器中断处理已迁移到 bsp/encoder.c 的 GROUP1_IRQHandler。
 * 编码器累计计数由 main.c 从 Encoder_getMotor1/2DeltaAndClear() 读取后累加。
 */

#include "system.h"

volatile int32_t  g_enc_left_count  = 0;
volatile int32_t  g_enc_right_count = 0;

/* 循迹遥测变量 (line_track.c 写, main.c 读) */
volatile int16_t  g_telem_pos       = 0;
volatile int16_t  g_telem_left      = 0;
volatile int16_t  g_telem_right     = 0;

/* 接收端行缓冲 (RX_DISPLAY_MODE 用, sensor_feed_byte 写, main 读) */
volatile char     g_rx_line[RX_LINE_MAX] = {0};
volatile uint8_t  g_rx_line_ready = 0;
