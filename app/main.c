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
#include <math.h>

/*===========================================================================
 * 配置
 *===========================================================================*/
#define ICM_TEST_MODE           1       /* 1=ICM独立测试, 0=正常循迹模式   */
#define POWERON_DELAY_MS        2000    /* 上电等待时间 (ms)              */

/*===========================================================================
 * 全局缓冲区 (static 避免栈溢出)
 *===========================================================================*/
static char g_ob[22];          /* OLED 格式化缓冲区    */

#if RX_DISPLAY_MODE
/*===========================================================================
 * ★ 接收端模式 (RX_DISPLAY_MODE = 1)
 *
 *   角色: 接收无线模块透传过来的串口数据, 显示到 OLED。
 *   数据流: 发送端 MCU ──PB6(TX)──► 无线模块A ─·无线·► 无线模块B
 *           ──► 本机 PB7(RX) ──► UART1 ISR ──► sensor_feed_byte (行缓冲)
 *           ──► g_rx_line ──► OLED 显示
 *
 *   协议: 发送端每 200ms 发一行 "123456\r\n", 本端按 \n 切行, 显示最新一行。
 *
 *   硬件: UART1 PB7=RX/PB6=TX (115200 8N1), OLED 软件 I2C PA10/PA11。
 *   注意: 接收端不接灰度传感器, sensor_feed_byte 在本模式下只做行缓冲。
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();

    /* 使能 UART1 RX 中断 (收无线模块透传的字节) */
    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    /* OLED 初始化 + 开机画面 */
    oled_init();
    delay_cycles(CPUCLK_FREQ / 10);          /* 100ms 等 OLED 稳定 */
    oled_clear();
    oled_show_string(0, 0, "RX READY");
    oled_show_string(2, 0, "waiting...");

    /* 主循环: 有新行就刷新 OLED 第 0 行 (覆盖式, 只显示最新) */
    while (1) {
        if (g_rx_line_ready) {
            /* 把行内容拷到本地缓冲, 补足空格覆盖残影 (OLED 6x8 字体, 一行 21 字符) */
            char loc[RX_LINE_MAX];
            uint8_t i = 0;
            while (i < (RX_LINE_MAX - 1) && g_rx_line[i] != '\0') {
                loc[i] = g_rx_line[i];
                i++;
            }
            while (i < 21) loc[i++] = ' ';   /* 用空格刷掉上一行残影 */
            loc[i] = '\0';

            oled_show_string(0, 0, loc);
            oled_show_string(2, 0, "got:              ");

            g_rx_line_ready = 0;             /* 清标志, 等下一行 */
        }
        delay_cycles(CPUCLK_FREQ / 200);     /* 5ms 轮询节拍 */
    }
}

#elif ICM_TEST_MODE
/*===========================================================================
 * ★ ICM-45686 独立测试模式
 *
 *   OLED 8 行显示 + UART 输出:
 *     0: === ICM45686 TEST ===
 *     1: W:xx SPI:xxx/100 T:xx
 *     2: GX:±xxxx  GY:±xxxx
 *     3: GZ:±xxxx  dps:±xx.x
 *     4: BZ:xxxx  BY:xxxx
 *     5: PP:x.x  MX:±xxxx
 *     6: MN:±xxxx  RMS:x.x
 *     7: STATUS:[=PASS==]
 *
 *   判定标准:
 *     WHO_AM_I ≠ 0xE9     → FAIL
 *     SPI 错误率 > 5/100  → FAIL
 *     静止噪声 P-P > 2.0  → FAIL
 *     温度异常             → FAIL
 *     全部通过              → PASS
 *===========================================================================*/

int main(void)
{
    SYSCFG_DL_init();

    /* 使能 UART RX 中断 + 初始化 UART 发送 */
    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);
    uart_pid_init();

    /* OLED 初始化 */
    oled_init();
    delay_cycles(CPUCLK_FREQ / 10);   /* 100ms 等 OLED 稳定 */

    /*=== ICM 诊断 ===*/
    oled_clear();
    oled_show_string(0, 0, "ICM INIT...        ");
    uart_putstr("\r\n=== ICM45686 TEST ===\r\n");

    bool icm_ok = icm45686_init();

    /* ★ AFTER INIT: 看配置是否生效 */
    {
        char rd[22];
        uint8_t regs[] = {0x72, 0x10, 0x1C, 0x1B, 0x0A,0x0B, 0x0C,0x0D};
        const char *names[] = {"WHO","PWR","G_CFG","A_CFG","GZ_H","GZ_L","T_H","T_L"};

        uart_putstr("--- AFTER INIT ---\r\n");
        oled_clear();
        oled_show_string(0, 0, "AFTER INIT:        ");
        for (uint8_t ri = 0; ri < 8; ri++) {
            uint8_t v = icm45686_read_reg(regs[ri]);
            uint8_t n = 0;
            rd[n++] = names[ri][0]; rd[n++] = names[ri][1];
            if (names[ri][2]) rd[n++] = names[ri][2];
            if (names[ri][3]) rd[n++] = names[ri][3];
            if (names[ri][4]) rd[n++] = names[ri][4];
            rd[n++] = '=';
            rd[n++] = "0123456789ABCDEF"[(v>>4)&0xF];
            rd[n++] = "0123456789ABCDEF"[v&0xF];
            while (n < 20) rd[n++] = ' ';
            rd[n] = 0;
            oled_show_string(ri, 0, rd);
        }
        delay_cycles(CPUCLK_FREQ * 2);
    }

    /* 串口打印启动信息 */
    uart_putstr(icm_ok ? "INIT: OK\r\n" : "INIT: FAIL\r\n");

    /* ★ 原始字节诊断 (ZDP 疯狂跳动排查): 连打 16 组 Z 轴高/低字节十六进制
     *   判读:
     *     · hi/lo 在 00/FF 乱跳        → SPI 通信问题 (时序/接线/CS)
     *     · hi/lo 稳定但拼接值大数乱跳  → 量程仍错或未进 LN 模式
     *     · 数值合理小幅波动            → 配置 OK, 是本底噪声 */
    uart_putstr("RAW Z (hi lo) x16:\r\n");
    {
        char db[24];
        for (uint8_t k = 0; k < 16; k++) {
            uint8_t hi, lo;
            (void)icm45686_diag_read_z(&hi, &lo);
            uint8_t n = 0;
            db[n++] = "0123456789ABCDEF"[(hi>>4)&0xF];
            db[n++] = "0123456789ABCDEF"[hi&0xF];
            db[n++] = ' ';
            db[n++] = "0123456789ABCDEF"[(lo>>4)&0xF];
            db[n++] = "0123456789ABCDEF"[lo&0xF];
            db[n++] = ' ';
            if ((k & 3) == 3) { db[n++] = '\r'; db[n++] = '\n'; }
            uart_puts(db, n);
            delay_cycles(CPUCLK_FREQ / 50);   /* 20ms 一组 */
        }
    }
    uart_putstr("\r\n");

    /* ★ 单字节读 vs burst 读 对比 (定位 lo=00 根因):
     *   每组打印: hi S_lo B_lo
     *     hi    = 高字节 (两种读法都拿, 应一致)
     *     S_lo  = 两次独立单字节读的低字节 (各拉一次 CS, icm45686_diag_read_z)
     *     B_lo  = burst 读的低字节 (CS 一直低, icm45686_read_regs)
     *   判读:
     *     S_lo 正常, B_lo=00      → burst 时序问题 (ICM45686 地址自增/驱动延迟)
     *     两者都 00                → 寄存器地址错或芯片没在该地址放数据
     *     两者都正常波动           → lo=00 是偶发现象, 别的原因 */
    uart_putstr("hi S_lo B_lo (x8):\r\n");
    {
        char db[24];
        for (uint8_t k = 0; k < 8; k++) {
            uint8_t s_hi, s_lo;
            (void)icm45686_diag_read_z(&s_hi, &s_lo);   /* 单字节读 */
            uint8_t buf[2];
            icm45686_read_regs(ICM_REG_GYRO_DATA_Z1_UI, buf, 2);  /* burst 读 */
            uint8_t b_lo = buf[1];
            uint8_t n = 0;
            db[n++] = "0123456789ABCDEF"[(s_hi>>4)&0xF];
            db[n++] = "0123456789ABCDEF"[s_hi&0xF];
            db[n++] = ' ';
            db[n++] = "0123456789ABCDEF"[(s_lo>>4)&0xF];
            db[n++] = "0123456789ABCDEF"[s_lo&0xF];
            db[n++] = ' ';
            db[n++] = "0123456789ABCDEF"[(b_lo>>4)&0xF];
            db[n++] = "0123456789ABCDEF"[b_lo&0xF];
            db[n++] = ' ';
            if ((k & 3) == 3) { db[n++] = '\r'; db[n++] = '\n'; }
            uart_puts(db, n);
            delay_cycles(CPUCLK_FREQ / 50);
        }
    }
    uart_putstr("\r\n");

    /* OLED 显示标题 */
    oled_clear();
    oled_show_string(0, 0, "=== ICM45686 TEST ===");
    /* 串口概要 */
    {
        uint8_t who     = icm45686_get_last_whoami();
        uint8_t spi_err = icm45686_spi_noise_test(100);
        float   temp    = icm45686_read_temp_c();
        char db[60]; uint8_t n = 0;
        n += fmt_u8_hex(db + n, who);
        db[n++] = ' '; db[n++] = 'E'; db[n++] = ':'; db[n++] = ' ';
        n += fmt_u8_dec(db + n, spi_err);
        db[n++] = '/'; db[n++] = '1'; db[n++] = '0'; db[n++] = '0';
        db[n++] = ' '; db[n++] = 'T'; db[n++] = ':'; db[n++] = ' ';
        n += fmt_fix1(db + n, (int16_t)(temp * 10.0f));
        db[n++] = 'C'; db[n++] = '\r'; db[n++] = '\n';
        uart_puts(db, n);
    }

    /*=== 统计变量 (精简显示后只保留 Z 轴 P-P 统计) ===*/
    int16_t d_min  =  32000;
    int16_t d_max  = -32000;
    uint16_t tick  = 0;
    uint16_t frame = 0;        /* 帧计数 */
    uint16_t samples   = 0;
    uint32_t hz_cnt = 0;       /* 1秒内 get_yaw 调用次数 (测实际节拍) */
    uint32_t hz_last = 0;      /* 上一秒的 Hz 值 (供显示) */
    uint16_t hz_tick = 0;      /* 1秒计时 (200 个 5ms 拍) */

    uart_putstr("STATUS: RUNNING\r\n");

    /* 上电前等小车静止 (内部已有零偏校准, 这里仅延时缓冲) */
    delay_cycles(CPUCLK_FREQ / 10);

    while (1) {
        /*=== Z 轴: 过采样去偏 (icm45686_read_gyro_z 内部 4 次去极值平均 + 去偏)
         *    静止时应稳定在 0 附近小幅抖动 ===*/
        int16_t gz_ub = icm45686_read_gyro_z();

        /*=== Yaw 积分 (每 5ms, 内含动态零偏跟踪 + 死区, 移植自 MPU6050)
         *    静止时应钉在 0 附近不动 (走开才是配置/噪声问题) ===*/
        int16_t yaw = icm45686_get_yaw();
        hz_cnt++;   /* 节拍统计 */

        /*=== 滑动统计峰峰值 (基于过采样后的 Z 值, 200ms 窗口) ===*/
        if (gz_ub < d_min) d_min = gz_ub;
        if (gz_ub > d_max) d_max = gz_ub;
        samples++;

        /*=== 每 ~200ms (=40拍×5ms) 刷新 OLED ===*/
        tick++;
        if (tick >= 40) {
            tick = 0;
            frame++;

            int16_t pp_10 = (int16_t)((int32_t)(d_max - d_min) * 10 / 131);
            int16_t dps_10 = (int16_t)((int32_t)gz_ub * 10 / 131);

            /* ★ Row 0: 标题 + 帧号 */
            {
                char l0[18];
                uint8_t n0 = 0;
                l0[n0++] = 'I'; l0[n0++] = 'C'; l0[n0++] = 'M';
                l0[n0++] = ' '; l0[n0++] = '#';
                n0 += fmt_u16_dec(l0 + n0, frame);
                while (n0 < 18) l0[n0++] = ' ';
                l0[n0] = 0;
                oled_show_string(0, 0, l0);
            }

            /* ★ Row 2: Z: (过采样去偏后 LSB, 静止应 ±20 内) */
            {
                char l[18];
                uint8_t n = 0;
                l[n++] = 'Z'; l[n++] = ':'; l[n++] = ' ';
                n += fmt_i16(l + n, gz_ub);
                while (n < 18) l[n++] = ' ';
                l[n] = 0;
                oled_show_string(2, 0, l);
            }

            /* ★ Row 3: D: (角速度 °/s, 1位小数 — 你要的"实际角度值") */
            {
                char l[18];
                uint8_t n = 0;
                l[n++] = 'D'; l[n++] = ':'; l[n++] = ' ';
                n += fmt_fix1(l + n, dps_10);
                while (n < 18) l[n++] = ' ';
                l[n] = 0;
                oled_show_string(3, 0, l);
            }

            /* ★ Row 4: P: (200ms 峰峰值 °/s, 1位小数 — 稳定性硬指标, 静止应 <0.5) */
            {
                char l[18];
                uint8_t n = 0;
                l[n++] = 'P'; l[n++] = ':'; l[n++] = ' ';
                n += fmt_fix1(l + n, pp_10);
                while (n < 18) l[n++] = ' ';
                l[n] = 0;
                oled_show_string(4, 0, l);
            }

            /* ★ Row 5: YAW: (积分角度, centidegree→°, 1位小数 — 静止应钉 0.0) */
            {
                char l[18];
                uint8_t n = 0;
                l[n++] = 'Y'; l[n++] = 'A'; l[n++] = 'W'; l[n++] = ':'; l[n++] = ' ';
                /* yaw 单位 centidegree (1°=100), 显示成 °.° 需 /10 → 0.01° 精度太大,
                 * 直接显示 yaw/100 整数° + 小数点 + (yaw%100)/10 一位小数 */
                n += fmt_fix1(l + n, yaw / 10);
                while (n < 18) l[n++] = ' ';
                l[n] = 0;
                oled_show_string(5, 0, l);
            }

            /* ★ Row 7: HZ: (实际节拍, 每5ms×200=1s 数 get_yaw 次数; 零飘排查用)
             *    理论 200Hz。若远小于此, 积分系数 gz*50/13100 偏大 → 单向漂移 */
            {
                char l[18];
                uint8_t n = 0;
                l[n++] = 'H'; l[n++] = 'Z'; l[n++] = ':'; l[n++] = ' ';
                n += fmt_u16_dec(l + n, (uint16_t)hz_last);
                while (n < 18) l[n++] = ' ';
                l[n] = 0;
                oled_show_string(7, 0, l);
            }

            /* 重置统计窗口 */
            d_min   = 32000;
            d_max   = -32000;
            samples = 0;

            /*=== 对外串口演示: 每 200ms 通过 UART1 (PB6=TX) 发送 "123456" ===
             *   外部设备 (USB-TTL + 上位机, 或另一片接 OLED 的 MCU) 收到后
             *   即可显示 "123456"。借鉴 chhol_stm32 对外串口思路。 */
            uart_send_oled_demo();
        }

        /*=== 1秒节拍统计 (200 个 5ms) ===*/
        hz_tick++;
        if (hz_tick >= 200) {
            hz_tick = 0;
            hz_last = hz_cnt;   /* 上一秒的调用次数 = 实际 Hz */
            hz_cnt = 0;
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CPUCLK_FREQ / 200);
    }
}

#else /* ICM_TEST_MODE == 0 — 正常循迹模式 */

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

    /* ★ ICM 诊断: 自检阶段连打 20 组, 抓"跳动"根因
     *   格式: D: hi lo | BE=xxxx (dps) | LE=xxxx (dps)
     *   - hi/lo: 0x0A/0x0B 各自单字节读的十六进制
     *   - BE: (hi<<8|lo) 大端拼, LE: (lo<<8|hi) 小端拼
     *   - dps: /131 换算 (±250dps 量程)
     *   判读:
     *     · hi/lo 都在 00/FF 附近抖 → 量程没配好或数据寄存器没就绪
     *     · BE 乱跳 LE 稳定 (或反之) → 字节序反了
     *     · BE/LE 都稳定但很大 → FS_SEL 配错 (实际不是 ±250dps)
     *     · 数值偶尔蹦尖刺 → 撕裂 (单字节读问题, burst 读应消除) */
    {
        char db[48];
        uart_putstr("D:hi lo|BE=xxxx|LE=xxxx\r\n");
        for (uint8_t k = 0; k < 20; k++) {
            uint8_t hi, lo;
            int16_t raw_be = icm45686_diag_read_z(&hi, &lo);   /* burst 读 */
            int16_t raw_le = (int16_t)(((uint16_t)lo << 8) | hi); /* 小端拼 */
            uint8_t n = 0;
            db[n++]='D'; db[n++]=':';
            db[n++]="0123456789ABCDEF"[(hi>>4)&0xF];
            db[n++]="0123456789ABCDEF"[hi&0xF];
            db[n++]=' ';
            db[n++]="0123456789ABCDEF"[(lo>>4)&0xF];
            db[n++]="0123456789ABCDEF"[lo&0xF];
            db[n++]=' '; db[n++]='B'; db[n++]='E'; db[n++]='=';
            uint16_t ub = (uint16_t)raw_be;
            db[n++]="0123456789ABCDEF"[(ub>>12)&0xF];
            db[n++]="0123456789ABCDEF"[(ub>>8)&0xF];
            db[n++]="0123456789ABCDEF"[(ub>>4)&0xF];
            db[n++]="0123456789ABCDEF"[ub&0xF];
            db[n++]=' '; db[n++]='L'; db[n++]='E'; db[n++]='=';
            uint16_t ul = (uint16_t)raw_le;
            db[n++]="0123456789ABCDEF"[(ul>>12)&0xF];
            db[n++]="0123456789ABCDEF"[(ul>>8)&0xF];
            db[n++]="0123456789ABCDEF"[(ul>>4)&0xF];
            db[n++]="0123456789ABCDEF"[ul&0xF];
            db[n++]='\r'; db[n++]='\n';
            uart_puts(db, n);
            delay_cycles(CPUCLK_FREQ / 20);   /* 50ms 一组, 20 组共 1s */
        }
    }
    uart_putstr("DIAG DONE\r\n");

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

    /* ★ 诊断统计: 滑动记录 raw 的最大/最小值 (每拍更新, 1秒重置一次) */
    int16_t d_min = 32000;
    int16_t d_max = -32000;
    uint16_t stat_tick = 0;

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

        /*=== 每拍: 采 raw 并更新滑动 min/max (用去偏后的值) ===*/
        uint8_t hi, lo;
        int16_t be = icm45686_diag_read_z(&hi, &lo);   /* 原始 raw */
        int16_t gz = be - icm45686_diag_get_bias();     /* 去偏后 (驱动实际用的) */
        if (gz < d_min) d_min = gz;
        if (gz > d_max) d_max = gz;

        /*=== 每 1秒 (200拍): 显示统计 ===*/
        tick++;
        stat_tick++;
        if (stat_tick >= 200) {     /* 200×5ms = 1s */
            stat_tick = 0;

            /* 第0行: 配置回读 + bias 值 */
            uint8_t cf = icm45686_read_reg_pub(ICM_REG_GYRO_CONFIG0);
            int16_t bias = icm45686_diag_get_bias();
            g_ob[0]='C'; g_ob[1]='F'; g_ob[2]='=';
            g_ob[3]="0123456789ABCDEF"[(cf>>4)&0xF];
            g_ob[4]="0123456789ABCDEF"[cf&0xF];
            g_ob[5]=' '; g_ob[6]='B'; g_ob[7]=':';
            fmt_i16(g_ob + 8, bias); g_ob[12]=0;
            oled_show_string(0, 0, g_ob);

            /* 第2行: 去偏后 raw 最小值 (GZmin, ±250dps下应 ±50) */
            g_ob[0]='n'; g_ob[1]=':'; g_ob[2]=' ';
            fmt_i16(g_ob + 3, d_min); g_ob[7]=' '; g_ob[8]=' '; g_ob[9]=' '; g_ob[10]=0;
            oled_show_string(2, 0, g_ob);

            /* 第4行: 去偏后 raw 最大值 */
            g_ob[0]='x'; g_ob[1]=':'; g_ob[2]=' ';
            fmt_i16(g_ob + 3, d_max); g_ob[7]=' '; g_ob[8]=' '; g_ob[9]=' '; g_ob[10]=0;
            oled_show_string(4, 0, g_ob);

            /* 第6行: 去偏后峰峰值 °/s (应 <1°/s) */
            int16_t pp = (int16_t)(d_max - d_min);
            g_ob[0]='P'; g_ob[1]='P'; g_ob[2]=':';
            fmt_fix1(g_ob + 3, (int16_t)((int32_t)pp * 10 / 131));
            g_ob[9]=' '; g_ob[10]=0;
            oled_show_string(6, 0, g_ob);

            d_min = 32000;
            d_max = -32000;
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CPUCLK_FREQ / 200);
    }
}

#endif /* ICM_TEST_MODE */
