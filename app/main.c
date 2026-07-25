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
#include "icm45686.h"
#include "kalman.h"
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

    /* ICM45686 初始化 + WHO_AM_I 自检 (内部 ~1s 零偏校准, 小车须静止) */
    bool icm_ok = icm45686_init();

    /* 循迹控制器初始化 */
    line_track_init();

    /* OLED 仪表盘静态布局 + ICM 自检状态 */
    if (icm_ok) {
        /* 显示 SPI 通信质量: 连续100次读 WHO_AM_I 的错误数 (0=完美) */
        extern uint8_t g_spi_err_count;
        char line0[18] = "ICM ERR   /100    ";   /* 17字符+\0 */
        line0[7]  = '0' + (g_spi_err_count / 10) % 10;
        line0[8]  = '0' + g_spi_err_count % 10;
        if (g_spi_err_count < 10) line0[7] = ' ';
        oled_show_string(0, 0, line0);
    } else {
        /* 失败时把读到的 WHO_AM_I 值显示出来, 便于诊断 (00=MISO全低, FF=MISO全高) */
        uint8_t who = icm45686_get_last_whoami();
        char line0[17] = "ICM FAIL WHO:    ";
        line0[13] = "0123456789ABCDEF"[(who >> 4) & 0x0F];
        line0[14] = "0123456789ABCDEF"[who & 0x0F];
        oled_show_string(0, 0, line0);
    }
    oled_show_string(2, 0, "RAW :             ");
    oled_show_string(4, 0, "GYR :             ");
    oled_show_string(6, 0, "YAW :             ");
    uart_putstr(icm_ok ? "ICM OK\r\n" : "ICM INIT FAIL\r\n");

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
    int16_t  yaw = 0;
    int16_t  gyr_filt = 0;                 /* 卡尔曼滤波后的角速度 (LSB) */

    /* 自适应卡尔曼滤波陀螺 Z 轴角速度 (每 5ms 节拍)
     *   q=过程噪声; r_min=转动时(弱滤波跟手); r_max=静止时(强滤波压噪)
     *   r 随新息 |z-x| 自动在 [r_min,r_max] 间调节: 静止强滤、转动弱滤, 一套参数兼顾。
     *   静止还抖→调大 r_max; 转动滞后→调小 r_min */
    kf1_t kf_gyro;
    kalman1_init_adaptive(&kf_gyro, 0.5f, 0.5f, 20.0f);

    while (1) {
        /*=== 循迹控制 ===*/
        line_track_run();

        /*=== ICM Yaw 累加 (每 5ms, 与驱动内部 dt 假设一致) ===*/
        yaw = icm45686_get_yaw();

        /*=== 陀螺角速度卡尔曼滤波 (每 5ms) ===*/
        gyr_filt = (int16_t)kalman1_update_adaptive(&kf_gyro, (float)icm45686_read_gyro_z());

        /*=== 每 200ms: OLED + UART 遥测 ===*/
        tick++;
        if (tick >= 40) {
            tick = 0;

            /*--- OLED: ICM 仪表盘 (真实物理量, 1位小数) ---*/
            /* 第2行 RAW (°/s) — 131 LSB = 1°/s, ×10 给 fmt_fix1 */
            g_ob[0]='R'; g_ob[1]='A'; g_ob[2]='W'; g_ob[3]=':'; g_ob[4]=' ';
            fmt_fix1(g_ob + 5, (int16_t)((int32_t)icm45686_read_gyro_z_raw() * 10 / 131));
            g_ob[11] = 0;
            oled_show_string(2, 0, g_ob);

            /* 第4行 GYR (°/s, 卡尔曼滤波后) */
            g_ob[0]='G'; g_ob[1]='Y'; g_ob[2]='R'; g_ob[3]=':'; g_ob[4]=' ';
            fmt_fix1(g_ob + 5, (int16_t)((int32_t)gyr_filt * 10 / 131));
            g_ob[11] = 0;
            oled_show_string(4, 0, g_ob);

            /* 第6行 YAW (°) — yaw 单位 0.1°, 即放大10倍的度数, 直接给 fmt_fix1 */
            g_ob[0]='Y'; g_ob[1]='A'; g_ob[2]='W'; g_ob[3]=':'; g_ob[4]=' ';
            fmt_fix1(g_ob + 5, yaw);
            g_ob[11] = 0;
            oled_show_string(6, 0, g_ob);

            /*--- UART 遥测帧 (循迹信息走串口, 不上 OLED) ---*/
            uart_pid_send_telemetry();
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CPUCLK_FREQ / 200);
    }
}
