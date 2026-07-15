/**
 * @file    main.c
 * @brief   循迹小车 — 位置PD控制 + OLED显示 + 精简串口遥测
 *
 * 上电等待2s后自动开始循迹。
 *
 * 控制: 位置PD(微分先行) → PWM限幅+斜坡 → 弯道自动降速
 *
 * 串口遥测 (UART1 PB6=TX, 115200 8N1):
 *   上电2s内: 每500ms输出传感器自检
 *   运行后:   每200ms输出紧凑遥测帧
 */

#include "system.h"
#include "motor.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"
#include "line_track.h"

/*===========================================================================
 * 配置
 *===========================================================================*/
#define POWERON_DELAY_MS        2000    /* 上电等待时间 (ms)              */

/*===========================================================================
 * 全局遥测缓冲区 (static 避免栈溢出)
 *===========================================================================*/
static char g_uart_buf[80];    /* 遥测帧缓冲区 (非栈) */
static char g_ob[22];          /* OLED 格式化缓冲区    */

/*===========================================================================
 * UART 中断: 传感器数据接收 + 错误恢复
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
 * fmt_i16 — 格式化 int16_t → buf, 右对齐4位+符号, 返回字节数
 *===========================================================================*/
static uint8_t fmt_i16(char *buf, int16_t val)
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

/*===========================================================================
 * fmt_i32 — 格式化 int32_t → buf, 右对齐6位+符号 (编码器用)
 *===========================================================================*/
static uint8_t fmt_i32(char *buf, int32_t val)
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
 * uart_putc — 发送单个字符 (忙等 TX FIFO 有空间)
 *
 * ★ 用 isTXFIFOFull 而非 transmitDataBlocking:
 *   - transmitDataBlocking 内部会开 TX 中断, 容易和 ISR 冲突
 *   - 直接写 TXDATA + 等 FIFO 有空间, 最简洁稳定
 *===========================================================================*/
static void uart_putc(char c)
{
    while (DL_UART_isTXFIFOFull(PID_UART_INST)) { }
    DL_UART_transmitData(PID_UART_INST, (uint8_t)c);
}

/*===========================================================================
 * uart_puts — 发送字符串
 *===========================================================================*/
static void uart_puts(const char *s, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++)
        uart_putc(s[i]);
}

/*===========================================================================
 * uart_putnl — 发送换行
 *===========================================================================*/
static void uart_putnl(void)
{
    uart_putc('\r');
    uart_putc('\n');
}

/*===========================================================================
 * uart_putstr — 发送 null-terminated 字符串
 *===========================================================================*/
static void uart_putstr(const char *s)
{
    while (*s) uart_putc(*s++);
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();
    motor_start();
    sensor_init();
#if 0
    /* ★ 编码器中断已禁用 — 故障定位:
     *   现象: 电机一转串口打印就停 (上电自检阶段电机不转时串口正常)。
     *   原因: MG513 编码器 330PPR, 高速转动 + PWM 噪声会在 PB18/PB21
     *         产生极高频率中断, GROUP2_IRQHandler 抢占主循环, 导致
     *         串口发送被饿死甚至触发 HardFault。
     *   当前编码器未接入控制环 (line_track.c 只用位置PD), 禁用对循迹零影响。
     *   确诊后如需重新启用, 将 #if 0 改回 #if 1。 */
    encoder_interrupt_init();
#endif

    /* 使能 UART RX 中断 (传感器)
     * ★ 只使能 RX, 其它中断源 (TX/RT/错误) 在 ISR 中兜底清除 */
    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    /* OLED 初始化 */
    oled_init();

    /* 循迹控制器初始化 */
    line_track_init();

    /* 上电启动消息 */
    oled_show_string(0, 0, "LINE TRACK PD    ");
    oled_show_string(2, 0, " BASE SPEED:200  ");
    oled_show_string(4, 0, "Kp=.375 Kd=1.0   ");
    oled_show_string(6, 0, " STARTING...     ");

    /*═══════════════════════════════════════════════════════════════
     * 阶段 1: 上电自检 (2s)
     *   每 500ms: S,blackcnt,[12bit],pos,encL,encR
     *═══════════════════════════════════════════════════════════════*/
    uart_putstr("SELFCHECK START\r\n");

    uint16_t wait_ms = 0;
    uint16_t selfchk = 0;

    while (wait_ms < POWERON_DELAY_MS) {
        delay_cycles(CPUCLK_FREQ / 200);   /* 5ms */
        wait_ms += 5;
        selfchk++;

        if (selfchk >= 100) {
            selfchk = 0;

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
            int16_t raw_pos = sensor_get_last_position();
            n += fmt_i16(g_uart_buf + n, raw_pos);

            /* enc */
            g_uart_buf[n++] = ',';
            n += fmt_i32(g_uart_buf + n, g_enc_left_count);
            g_uart_buf[n++] = ',';
            n += fmt_i32(g_uart_buf + n, g_enc_right_count);

            g_uart_buf[n++] = '\r';
            g_uart_buf[n++] = '\n';
            uart_puts(g_uart_buf, n);
        }
    }

    uart_putstr("SELFCHECK DONE\r\n");
    uart_putstr("TRACK\r\n");

    /*═══════════════════════════════════════════════════════════════
     * 阶段 2: 循迹运行
     *
     *   每 200ms 输出紧凑遥测:
     *   T,pos,base,diff,left,right,P,D,lost,encL,encR,[11s],bc
     *
     *   字段: pos=位置(-550~550) base=基础速度(200) diff=PD差速量
     *         left/right=实际PWM P=P项(整数移位) D=D项(整数移位)
     *         lost=丢线 encL/encR=编码器 [12s]=传感器二进制 bc=黑线数
     *
     *   约 70~75 字节/帧, 115200下 ~6.5ms 发完,
     *   不会阻塞下一个 5ms 控制周期太久。
     *═══════════════════════════════════════════════════════════════*/
    uint16_t tick = 0;
    int16_t  pos = 0, left = 0, right = 0;

    while (1) {
        /*=== 循迹控制 ===*/
        line_track_run();
        pos   = g_telem_pos;
        left  = g_telem_left;
        right = g_telem_right;

        /*=== 每 200ms: OLED + UART 遥测 ===*/
        tick++;
        if (tick >= 40) {
            tick = 0;

            /*--- OLED ---*/
            g_ob[0] = 'P'; g_ob[1] = 'O'; g_ob[2] = 'S'; g_ob[3] = ':';
            fmt_i16(g_ob + 4, pos);
            g_ob[9]  = ' ';
            g_ob[10] = 0;
            oled_show_string(2, 0, g_ob);

            g_ob[0] = 'L'; g_ob[1] = ':';
            fmt_i16(g_ob + 2, left);
            g_ob[7] = ' ';
            g_ob[8] = 'R'; g_ob[9] = ':';
            fmt_i16(g_ob + 10, right);
            g_ob[15] = ' ';
            g_ob[16] = 0;
            oled_show_string(4, 0, g_ob);

            /*--- UART 遥测 (紧凑格式) ---*/
            int16_t dbg_p, dbg_d, dbg_base, dbg_diff;
            uint8_t dbg_lost;

            line_track_get_debug(&dbg_p, &dbg_d, &dbg_base, &dbg_diff, &dbg_lost);

            uint8_t n = 0;

            /* T,pos,base,diff,left,right,P,D,lost,encL,encR,[12s],bc */
            g_uart_buf[n++] = 'T';

            g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, pos);
            g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, dbg_base);
            g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, dbg_diff);
            g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, left);
            g_uart_buf[n++] = ','; n += fmt_i16(g_uart_buf + n, right);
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

        /*=== 5ms 延时 ===*/
        delay_cycles(CPUCLK_FREQ / 200);
    }
}
