/**
 * @file    main.c
 * @brief   循迹小车 — 位置PD控制 + OLED显示 + 精简串口遥测
 *
 * 上电等待2s后自动开始循迹。
 *
 * 控制: 位置PD(微分先行) → PWM限幅 → 弯道自动降速
 *
 * 串口遥测 (UART1 PB6=TX, 115200 8N1):
 *   上电2s内: 每500ms输出传感器自检
 *   运行后:   每200ms输出紧凑遥测帧
 *
 *   串口收发/帧组装由 uart 模块 (uart_pid.*) 封装, 本文件只做:
 *     初始化 → 上电自检阶段 → 循迹运行主循环 (控制 + OLED + 遥测调度)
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
 * 全局缓冲区 (static 避免栈溢出)
 *===========================================================================*/
static char g_ob[22];          /* OLED 格式化缓冲区    */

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
            uart_pid_send_selfcheck();
        }
    }

    uart_putstr("SELFCHECK DONE\r\n");
    uart_putstr("TRACK\r\n");

    /*═══════════════════════════════════════════════════════════════
     * 阶段 2: 循迹运行
     *   每 200ms: OLED 显示 + 紧凑遥测帧 (详见 uart_pid_send_telemetry)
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

            /*--- UART 遥测帧 ---*/
            uart_pid_send_telemetry();
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CPUCLK_FREQ / 200);
    }
}
