/**
 * @file    uart_pid.c
 * @brief   UART1: 传感器RX + 遥测TX + 错误恢复
 *
 * UART1 (PID_UART): PB6=TX, PB7=RX, 115200 8N1
 *
 * 职责:
 *   - UART1_IRQHandler: 传感器数据接收 + 所有中断源兜底清除
 *   - 底层发送 (uart_putc/puts/putnl/putstr) — 忙等, 不依赖中断
 *   - 整数格式化 (fmt_i16/fmt_i32/fmt_fix1 等) — UART 帧与 OLED 显示共用
 *   - 遥测帧组装 (uart_pid_send_selfcheck / uart_pid_send_telemetry)
 */

#include "system.h"
#include "sensor.h"
#include "line_track.h"
#include "uart_pid.h"

/* 遥测帧缓冲区 (static 避免栈溢出) */
static char g_uart_buf[80];

/*===========================================================================
 * UART1 中断: 传感器数据接收 + 错误恢复
 *===========================================================================*/
void PID_UART_INST_IRQHandler(void)
{
    uint32_t iidx = DL_UART_Main_getPendingInterrupt(PID_UART_INST);

    switch (iidx) {
    case DL_UART_MAIN_IIDX_RX:
        sensor_feed_byte(DL_UART_receiveData(PID_UART_INST));
        break;

    case DL_UART_MAIN_IIDX_TX:
        DL_UART_disableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_TX);
        break;

    case DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR:
        DL_UART_clearInterruptStatus(PID_UART_INST,
            DL_UART_INTERRUPT_RX_TIMEOUT_ERROR);
        break;

    case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        DL_UART_clearInterruptStatus(PID_UART_INST,
            DL_UART_INTERRUPT_OVERRUN_ERROR);
        break;

    case DL_UART_MAIN_IIDX_PARITY_ERROR:
    case DL_UART_MAIN_IIDX_FRAMING_ERROR:
    case DL_UART_MAIN_IIDX_BREAK_ERROR:
    case DL_UART_MAIN_IIDX_NOISE_ERROR:
        DL_UART_clearInterruptStatus(PID_UART_INST,
            (DL_UART_INTERRUPT_PARITY_ERROR | DL_UART_INTERRUPT_FRAMING_ERROR |
             DL_UART_INTERRUPT_BREAK_ERROR | DL_UART_INTERRUPT_NOISE_ERROR));
        break;

    default:
        DL_UART_clearInterruptStatus(PID_UART_INST,
            (DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_TX |
             DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
             DL_UART_INTERRUPT_OVERRUN_ERROR |
             DL_UART_INTERRUPT_PARITY_ERROR |
             DL_UART_INTERRUPT_FRAMING_ERROR |
             DL_UART_INTERRUPT_BREAK_ERROR |
             DL_UART_INTERRUPT_NOISE_ERROR));
        break;
    }
}

/*===========================================================================
 * 底层发送
 *===========================================================================*/

void uart_putc(char c)
{
    while (DL_UART_isTXFIFOFull(PID_UART_INST)) { }
    DL_UART_transmitData(PID_UART_INST, (uint8_t)c);
}

void uart_puts(const char *s, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++)
        uart_putc(s[i]);
}

void uart_putnl(void)
{
    uart_putc('\r');
    uart_putc('\n');
}

void uart_putstr(const char *s)
{
    while (*s) uart_putc(*s++);
}

/*===========================================================================
 * 整数格式化 → buf, 右对齐, 返回写入字节数
 *===========================================================================*/

uint8_t fmt_i16(char *buf, int16_t val)
{
    uint8_t i = 0;
    if (val < 0) { buf[i++] = '-'; val = -val; }
    else         { buf[i++] = ' '; }
    if (val >= 1000) buf[i++] = '0' + (val / 1000) % 10;
    else             buf[i++] = ' ';
    if (val >= 100)  buf[i++] = '0' + (val / 100)  % 10;
    else             buf[i++] = ' ';
    if (val >= 10)   buf[i++] = '0' + (val / 10)   % 10;
    else             buf[i++] = ' ';
    buf[i++] = '0' + (val % 10);
    return i;
}

uint8_t fmt_fix1(char *buf, int16_t val_x10)
{
    uint8_t i = 0;
    if (val_x10 < 0) { buf[i++] = '-'; val_x10 = -val_x10; }
    else             { buf[i++] = ' '; }
    uint16_t ip = (uint16_t)(val_x10 / 10);
    uint8_t  fp = (uint8_t)(val_x10 % 10);
    if (ip >= 100) buf[i++] = '0' + (ip / 100) % 10;
    else           buf[i++] = ' ';
    if (ip >= 10)  buf[i++] = '0' + (ip / 10)  % 10;
    else           buf[i++] = ' ';
    buf[i++] = '0' + (ip % 10);
    buf[i++] = '.';
    buf[i++] = '0' + fp;
    return i;
}

uint8_t fmt_i32(char *buf, int32_t val)
{
    uint8_t i = 0;
    if (val < 0) { buf[i++] = '-'; val = -val; }
    else         { buf[i++] = ' '; }
    if (val >= 100000) buf[i++] = '0' + (val / 100000) % 10;
    else               buf[i++] = ' ';
    if (val >= 10000)  buf[i++] = '0' + (val / 10000)  % 10;
    else               buf[i++] = ' ';
    if (val >= 1000)   buf[i++] = '0' + (val / 1000)   % 10;
    else               buf[i++] = ' ';
    if (val >= 100)    buf[i++] = '0' + (val / 100)    % 10;
    else               buf[i++] = ' ';
    if (val >= 10)     buf[i++] = '0' + (val / 10)     % 10;
    else               buf[i++] = ' ';
    buf[i++] = '0' + (val % 10);
    return i;
}

uint8_t fmt_u8_hex(char *buf, uint8_t val)
{
    buf[0] = "0123456789ABCDEF"[(val >> 4) & 0x0F];
    buf[1] = "0123456789ABCDEF"[val & 0x0F];
    return 2;
}

uint8_t fmt_u8_dec(char *buf, uint8_t val)
{
    uint8_t i = 0;
    if (val >= 100) buf[i++] = '0' + (val / 100) % 10;
    else            buf[i++] = ' ';
    if (val >= 10)  buf[i++] = '0' + (val / 10)  % 10;
    else            buf[i++] = ' ';
    buf[i++] = '0' + (val % 10);
    return i;
}

uint8_t fmt_u16_dec(char *buf, uint16_t val)
{
    uint8_t i = 0;
    if (val >= 10000) buf[i++] = '0' + (val / 10000) % 10;
    if (val >= 1000)  buf[i++] = '0' + (val / 1000)  % 10;
    if (val >= 100)   buf[i++] = '0' + (val / 100)   % 10;
    if (val >= 10)    buf[i++] = '0' + (val / 10)    % 10;
    buf[i++] = '0' + (val % 10);
    return i;
}

/*===========================================================================
 * 初始化
 *===========================================================================*/
void uart_pid_init(void)
{
    const char *banner = "READY\r\n";
    for (int i = 0; banner[i]; i++)
        DL_UART_Main_transmitDataBlocking(PID_UART_INST, (uint8_t)banner[i]);
}

/*===========================================================================
 * 自检帧 (上电阶段, 每 500ms)
 *   格式: S,blackcnt,[12bit],pos,encL,encR
 *===========================================================================*/
void uart_pid_send_selfcheck(void)
{
    uint8_t n = 0;
    g_uart_buf[n++] = 'S';
    g_uart_buf[n++] = ',';

    /* blackcnt */
    uint8_t bc = sensor_get_black_count();
    if (bc >= 10) g_uart_buf[n++] = '0' + (bc / 10);
    else          g_uart_buf[n++] = '0';
    g_uart_buf[n++] = '0' + (bc % 10);
    g_uart_buf[n++] = ',';

    /* [12bit] */
    g_uart_buf[n++] = '[';
    for (uint8_t s = 0; s < 12; s++)
        g_uart_buf[n++] = sensor_get_raw(s) ? '1' : '0';
    g_uart_buf[n++] = ']';
    g_uart_buf[n++] = ',';

    /* position */
    n += fmt_i16(g_uart_buf + n, sensor_get_last_position());

    /* enc */
    g_uart_buf[n++] = ',';
    n += fmt_i32(g_uart_buf + n, g_enc_left_count);
    g_uart_buf[n++] = ',';
    n += fmt_i32(g_uart_buf + n, g_enc_right_count);

    g_uart_buf[n++] = '\r';
    g_uart_buf[n++] = '\n';
    uart_puts(g_uart_buf, n);
}

/*===========================================================================
 * 遥测帧 (运行阶段, 每 200ms)
 *   格式: T,pos,base,diff,left,right,P,D,lost,encL,encR,[12s],bc
 *
 *   字段: pos=位置 base=基础速度 diff=PD差速量
 *         left/right=实际占空比% P=P项 D=D项
 *         lost=丢线 encL/encR=编码器累计 [12s]=传感器二进制 bc=黑线数
 *===========================================================================*/
void uart_pid_send_telemetry(void)
{
    int16_t dbg_p, dbg_d, dbg_base, dbg_diff;
    uint8_t dbg_lost;

    line_track_get_debug(&dbg_p, &dbg_d, &dbg_base, &dbg_diff, &dbg_lost);

    uint8_t n = 0;

    g_uart_buf[n++] = 'T';

    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, g_telem_pos);
    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, dbg_base);
    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, dbg_diff);
    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, g_telem_left);
    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, g_telem_right);
    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, dbg_p);
    g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, dbg_d);
    g_uart_buf[n++] = ','; g_uart_buf[n++] = dbg_lost ? '1' : '0';
    g_uart_buf[n++] = ','; n += fmt_i32(g_uart_buf + n, g_enc_left_count);
    g_uart_buf[n++] = ','; n += fmt_i32(g_uart_buf + n, g_enc_right_count);

    g_uart_buf[n++] = ','; g_uart_buf[n++] = '[';
    for (uint8_t s = 0; s < 12; s++)
        g_uart_buf[n++] = sensor_get_raw(s) ? '1' : '0';
    g_uart_buf[n++] = ']';

    g_uart_buf[n++] = ','; {
        uint8_t bc = sensor_get_black_count();
        if (bc >= 10) g_uart_buf[n++] = '0' + (bc / 10);
        else          g_uart_buf[n++] = '0';
        g_uart_buf[n++] = '0' + (bc % 10);
    }

    g_uart_buf[n++] = '\r';
    g_uart_buf[n++] = '\n';
    uart_puts(g_uart_buf, n);
}

/*===========================================================================
 * 对外数据串口演示
 *===========================================================================*/
void uart_send_oled_demo(void)
{
    static const char demo[] = "123456\r\n";
    uart_putstr(demo);
}
