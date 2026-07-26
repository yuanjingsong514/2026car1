/**
 * @file    uart_pid.c
 * @brief   UART1: 传感器RX + 遥测TX + 错误恢复
 *
 * UART1: PB6=TX, PB7=RX, 115200 8N1
 *
 * 职责:
 *   - UART1_IRQHandler: 传感器数据接收 + 所有中断源兜底清除
 *   - 底层发送 (uart_putc/puts/putnl/putstr) — 忙等, 不依赖中断
 *   - 整数格式化 (fmt_i16/fmt_i32) — UART 帧与 OLED 显示共用
 *   - 遥测帧组装 (uart_pid_send_selfcheck / uart_pid_send_telemetry)
 *
 * 对齐参考 D:\BaiduNetdiskDownload\Vscode\demo\MSPM0G3507\UART\uart_echo
 */

#include "system.h"
#include "sensor.h"
#include "line_track.h"
#include "uart_pid.h"

/* 遥测帧缓冲区 (static 避免栈溢出, 原 main.c 的 g_uart_buf) */
static char g_uart_buf[80];

/* 指令接收缓冲区 (指令解析尚未启用, 预留) */
static char    g_rx_buf[64];
static uint8_t g_rx_idx = 0;

/*===========================================================================
 * UART1 中断: 传感器数据接收 + 错误恢复
 *
 * ★ 关键: 必须处理所有已使能/可能触发的中断源, 否则未清除的中断标志
 *        会导致中断风暴 → 系统锁死。
 *===========================================================================*/
void UART1_IRQHandler(void)
{
    uint32_t iidx = DL_UART_Main_getPendingInterrupt(PID_UART_INST);

    switch (iidx) {
    case DL_UART_MAIN_IIDX_RX:
        /* 接收传感器数据 */
        sensor_feed_byte(DL_UART_receiveData(PID_UART_INST));
        break;

    case DL_UART_MAIN_IIDX_TX:
        /* TX 完成 — 关闭 TX 中断 (平时发送用忙等, 不依赖中断) */
        DL_UART_disableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_TX);
        break;

    case DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR:
        /* 接收超时 — 清除标志即可 */
        DL_UART_clearInterruptStatus(PID_UART_INST,
            DL_UART_INTERRUPT_RX_TIMEOUT_ERROR);
        break;

    case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        /* RX FIFO 溢出 — 读出残留数据 + 清标志, 防止锁死 */
        DL_UART_clearInterruptStatus(PID_UART_INST,
            DL_UART_INTERRUPT_OVERRUN_ERROR);
        break;

    case DL_UART_MAIN_IIDX_PARITY_ERROR:
    case DL_UART_MAIN_IIDX_FRAMING_ERROR:
    case DL_UART_MAIN_IIDX_BREAK_ERROR:
    case DL_UART_MAIN_IIDX_NOISE_ERROR:
        /* 通信错误 — 一律清除, 不让错误中断卡住系统 */
        DL_UART_clearInterruptStatus(PID_UART_INST,
            (DL_UART_INTERRUPT_PARITY_ERROR | DL_UART_INTERRUPT_FRAMING_ERROR |
             DL_UART_INTERRUPT_BREAK_ERROR | DL_UART_INTERRUPT_NOISE_ERROR));
        break;

    default:
        /* 未知中断源 — 清除 RX/TX/所有错误, 安全兜底 */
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

/* uart_putc — 发送单个字符 (忙等 TX FIFO 有空间)
 *
 * ★ 用 isTXFIFOFull 而非 transmitDataBlocking:
 *   - transmitDataBlocking 内部会开 TX 中断, 容易和 ISR 冲突
 *   - 直接写 TXDATA + 等 FIFO 有空间, 最简洁稳定 */
void uart_putc(char c)
{
    while (DL_UART_isTXFIFOFull(PID_UART_INST)) { }
    DL_UART_transmitData(PID_UART_INST, (uint8_t)c);
}

/* uart_puts — 发送定长字符串 */
void uart_puts(const char *s, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++)
        uart_putc(s[i]);
}

/* uart_putnl — 发送换行 */
void uart_putnl(void)
{
    uart_putc('\r');
    uart_putc('\n');
}

/* uart_putstr — 发送 null-terminated 字符串 */
void uart_putstr(const char *s)
{
    while (*s) uart_putc(*s++);
}

/*===========================================================================
 * 整数格式化 → buf, 右对齐, 返回写入字节数
 *===========================================================================*/

/* fmt_i16 — int16_t → buf, 右对齐4位+符号 */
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

/* fmt_fix1 — 放大10倍的有符号值 → buf, 格式 "sIII.d" (符号+3位整数+'.'+1位小数)
 * 输入 val_x10 表示真实值的 10 倍 (如 123 → "12.3", -5 → " -0.5")。
 * 共 6 字符, 右对齐。供 OLED 显示带小数的物理量 (°/s、°) 使用。 */
uint8_t fmt_fix1(char *buf, int16_t val_x10)
{
    uint8_t i = 0;
    if (val_x10 < 0) { buf[i++] = '-'; val_x10 = -val_x10; }
    else             { buf[i++] = ' '; }
    uint16_t ip = (uint16_t)(val_x10 / 10);   /* 整数部分 */
    uint8_t  fp = (uint8_t)(val_x10 % 10);    /* 小数部分 */
    if (ip >= 100) buf[i++] = '0' + (ip / 100) % 10;
    else           buf[i++] = ' ';
    if (ip >= 10)  buf[i++] = '0' + (ip / 10)  % 10;
    else           buf[i++] = ' ';
    buf[i++] = '0' + (ip % 10);
    buf[i++] = '.';
    buf[i++] = '0' + fp;
    return i;
}

/* fmt_i32 — int32_t → buf, 右对齐6位+符号 (编码器用) */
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

/*===========================================================================
 * ICM 测试辅助格式化 (新)
 *===========================================================================*/

/* fmt_u8_hex — uint8_t → 2位十六进制 (如 "E9", "0A") */
uint8_t fmt_u8_hex(char *buf, uint8_t val)
{
    buf[0] = "0123456789ABCDEF"[(val >> 4) & 0x0F];
    buf[1] = "0123456789ABCDEF"[val & 0x0F];
    return 2;
}

/* fmt_u8_dec — uint8_t → 最多3位十进制 (0~255), 右对齐, 始终3字符 */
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

/* fmt_u16_dec — uint16_t → 最多5位十进制 (0~65535) */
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
    /* 暂不启用 RX 中断 — 先用遥测确认小车运动正常 */
    g_rx_idx = 0;
    g_rx_idx = 0;

    /* 启动消息 */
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
 *   字段: pos=位置(-550~550) base=基础速度(200) diff=PD差速量
 *         left/right=实际PWM P=P项(整数移位) D=D项(整数移位)
 *         lost=丢线 encL/encR=编码器 [12s]=传感器二进制 bc=黑线数
 *
 *   约 70~75 字节/帧, 115200下 ~6.5ms 发完,
 *   不会阻塞下一个 5ms 控制周期太久。
 *===========================================================================*/
void uart_pid_send_telemetry(void)
{
    int16_t dbg_p, dbg_d, dbg_base, dbg_diff;
    uint8_t dbg_lost;

    line_track_get_debug(&dbg_p, &dbg_d, &dbg_base, &dbg_diff, &dbg_lost);

    uint8_t n = 0;

    /* T,pos,base,diff,left,right,P,D,lost,encL,encR,[12s],bc */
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

    /* [12bit] — 紧凑, 无空格 */
    g_uart_buf[n++] = ','; g_uart_buf[n++] = '[';
    for (uint8_t s = 0; s < 12; s++)
        g_uart_buf[n++] = sensor_get_raw(s) ? '1' : '0';
    g_uart_buf[n++] = ']';

    /* blackcnt */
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
 *
 *   复用 UART1 (PB6=TX, 115200 8N1), 周期性发送 "123456\r\n"。
 *   外部设备 (另一片 MCU + OLED, 或 USB-TTL + 上位机) 收到后显示 "123456"。
 *
 *   借鉴参考工程 D:\BaiduNetdiskDownload\chhol_stm32 的 "对外串口" 思路:
 *     该工程用 STM32 USART2 (PA2=TX) 做对外输出;
 *     本工程是 MSPM0G3507, 用 DriverLib 的忙等发送 (uart_putc), 不依赖中断,
 *     与现有 PID_UART 收发共存于同一外设。
 *===========================================================================*/
void uart_send_oled_demo(void)
{
    /* "123456" + 换行 — 对端按行解析即可显示 */
    static const char demo[] = "123456\r\n";
    uart_putstr(demo);
}
