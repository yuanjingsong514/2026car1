/**
 * @file    uart_pid.h
 * @brief   UART1: 传感器 RX + 遥测 TX + 错误恢复
 *
 * UART1: PB6=TX, PB7=RX, 115200 8N1
 */

#ifndef __UART_PID_H__
#define __UART_PID_H__

#include <stdint.h>

/* 全局编码器计数变量（extern，由 main.c/system.c 定义） */
extern volatile int32_t g_enc_left_count;
extern volatile int32_t g_enc_right_count;

/*===========================================================================
 * 初始化
 *===========================================================================*/
void uart_pid_init(void);

/*===========================================================================
 * 底层发送 (忙等 TX FIFO, 不依赖中断)
 *===========================================================================*/
void uart_putc(char c);
void uart_puts(const char *s, uint8_t len);
void uart_putnl(void);
void uart_putstr(const char *s);

/*===========================================================================
 * 整数格式化 → buf, 右对齐, 返回写入字节数
 *===========================================================================*/
uint8_t fmt_i16(char *buf, int16_t val);
uint8_t fmt_i32(char *buf, int32_t val);
uint8_t fmt_fix1(char *buf, int16_t val_x10);
uint8_t fmt_u8_hex(char *buf, uint8_t val);
uint8_t fmt_u8_dec(char *buf, uint8_t val);
uint8_t fmt_u16_dec(char *buf, uint16_t val);

/*===========================================================================
 * 遥测帧
 *===========================================================================*/
void uart_pid_send_selfcheck(void);
void uart_pid_send_telemetry(void);
void uart_send_oled_demo(void);

#endif /* __UART_PID_H__ */
