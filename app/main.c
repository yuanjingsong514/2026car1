/**
 * @file    main.c
 * @brief   循迹小车 — 位置PD控制 + OLED显示 + UART遥测
 *           + ICM45686 陀螺仪 + 卡尔曼滤波
 *           + AT8236 电机驱动 + 编码器 + 舵机 + S2启停 + VM电压检测
 *
 * 上电等待2s后按S2启动循迹。
 *
 * 控制: 位置PD(微分先行) → PWM百分比限幅 → AT8236 电机
 * 舵机: 大偏移时辅助转向，小偏移时保持中位
 */

#include "system.h"
#include "motor.h"
#include "encoder.h"
#include "steering.h"
#include "start_switch.h"
#include "vm_sense.h"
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
#define ICM_TEST_MODE           0       /* 1=ICM独立测试, 0=正常循迹模式   */
#define OLED_TEST_MODE          0       /* 1=OLED纯点灯诊断, 0=正常循迹    */
#define POWERON_DELAY_MS        2000    /* 上电等待时间 (ms)              */

/* 主循环周期：5ms (200Hz) */
#define CONTROL_LOOP_DELAY_CYCLES (CPUCLK_FREQ / 200)

/* VM 电压采样周期：每 25 个 tick (0.5s) 测一次 */
#define VM_SENSE_PERIOD_TICKS 25u

/* 陀螺仪诊断统计周期：每 200 个 tick (1s) */
#define STAT_DISPLAY_TICKS 200u

/* OLED 遥测周期：每 40 个 tick (200ms) */
#define OLED_TELEM_TICKS 40u

/* OLED 行驶计时刷新周期：每 20 个 tick (100ms)，够显示到十分位 */
#define TIME_DISPLAY_TICKS 20u

/* 自检周期：每 100 个 tick (500ms) */
#define SELFCHECK_TICKS 100u

/*===========================================================================
 * 12路灰度传感器 — 中间/外侧分区边界
 *
 * 中间2路（探头 index 5~6）对应的 position_index 范围是 -0.5~+0.5；
 * 超出这个范围就是外侧10路，舵机介入修正。
 * 这个值应与 sensor.c 的权重表对齐（12探头，weight_i=i-5.5，加权平均）。
 *===========================================================================*/

/*===========================================================================
 * 舵机脉宽标定策略（精确点位查表版）
 *  - 直线区(探头5/6, |positionIndex|≤0.5 死区): 舵机回中 1500μs
 *  - 右舵点位(实车标定): 7=1570 · 8=1620 · 9=1710μs
 *  - 左舵对称:           4=1430 · 3=1380 · 2=1290μs
 *  死区外按相邻探头点位分段线性插值 → 落在两探头之间也连续平滑。
 *  具体查表见 pulseFromAbsPosition()。
 *===========================================================================*/

/* 丢线追舵：右转(顺时针,脉宽>1500)丢线时舵机打满到1720,把线找回来。轮速保持。 */
#define STEER_CENTER_US        1500u
#define LOSS_RIGHT_FULL_US     1720u   /* 右转丢线 → 舵机右满舵(顺时针救线) */

/*===========================================================================
 * 舵机 + 后轮差速协同循迹策略（按探头分区）
 *
 *  探头编号（站在车后往前看）：0=车最左 ... 5,6=中间 ... 11=车最右
 *   - 舵机: 全程按位置查表纠偏(6/7/8/9=1500/1570/1620/1710μs, 左舵对称)
 *   - 电机: 全程两轮同速 LINE_BASE_SPEED、不差速，转向 100% 靠舵机摆动
 *   - 丢线: 轮速冻结(last_*_pct) + 右舵救线1720μs
 *===========================================================================*/

/*===========================================================================
 * 全局缓冲区 (static 避免栈溢出)
 *===========================================================================*/
/* OLED 现在只显示行驶时间，格式化在 oled_show_time() 内用局部缓冲，
 * 原 g_ob 遥测缓冲区已不再需要。 */

#if RX_DISPLAY_MODE
/*===========================================================================
 * ★ 接收端模式 (RX_DISPLAY_MODE = 1)
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();

    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    oled_init();
    delay_cycles(CPUCLK_FREQ / 10);
    oled_clear();
    oled_show_string(0, 0, "RX READY");
    oled_show_string(2, 0, "waiting...");

    while (1) {
        if (g_rx_line_ready) {
            char loc[RX_LINE_MAX];
            uint8_t i = 0;
            while (i < (RX_LINE_MAX - 1) && g_rx_line[i] != '\0') {
                loc[i] = g_rx_line[i];
                i++;
            }
            while (i < 21) loc[i++] = ' ';
            loc[i] = '\0';
            oled_show_string(0, 0, loc);
            oled_show_string(2, 0, "got:              ");
            g_rx_line_ready = 0;
        }
        delay_cycles(CPUCLK_FREQ / 200);
    }
}

#elif OLED_TEST_MODE
/*===========================================================================
 * ★ OLED 纯点灯诊断模式 (OLED_TEST_MODE = 1)
 *
 *  只调 SYSCFG_DL_init() + oled_init()，不碰电机/ADC/编码器/UART/陀螺仪。
 *  显示 4 行字 + 每秒闪烁一次（display on/off 切换）。
 *
 *  判断标准：
 *    - 屏幕亮、闪烁         → OLED 硬件好。循迹版黑屏是主循环里外设/中断干扰，告诉我我查。
 *    - 屏幕完全不亮         → 硬件问题（代码已和能亮的 mpu6050初步运动 分支完全一致）。
 *      按下面顺序排查硬件：
 *        ① VCC 改接 3.3V！现在接 5V 极可能就是元凶（SSD1306 逻辑是 3.3V）
 *        ② 用万用表量 PA11(SCL)：3.3V 左右=程序在跑总线正常；0V=总线被拉死
 *        ③ 检查 SDA/SCL/VCC/GND 四线有无松动、接反
 *        ④ 屏可能已损坏（长期 5V），换块屏试
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();
    oled_init();

    oled_show_string(0, 0, "OLED OK");
    oled_show_string(2, 0, "SDA=PA10");
    oled_show_string(4, 0, "SCL=PA11");
    oled_show_string(6, 0, "blink..");

    uint8_t on = 1;
    while (1) {
        if (on) oled_display_on();    else oled_display_off();
        on = !on;
        delay_cycles(CPUCLK_FREQ);    /* 1s 切换一次，肉眼可见闪烁 */
    }
}

#elif ICM_TEST_MODE
/*===========================================================================
 * ★ ICM-45686 独立测试模式 (保持不变，完整保留)
 *===========================================================================*/

int main(void)
{
    SYSCFG_DL_init();

    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);
    uart_pid_init();

    oled_init();
    delay_cycles(CPUCLK_FREQ / 10);

    oled_clear();
    oled_show_string(0, 0, "ICM INIT...        ");
    uart_putstr("\r\n=== ICM45686 TEST ===\r\n");

    bool icm_ok = icm45686_init();
    uint8_t who = icm45686_get_last_whoami();

    /*=== OLED 永久显示 ICM 通信诊断结果 ===
     * WHO=E9 → 通信完美   WHO=FF → MISO 悬空(线没接)   WHO=00 → MISO 拉低(短路)
     * WHO=其他 → 通信位错误(SCK 接触不良/线太长) */
    oled_clear();
    {
        char l0[17] = "WHO:  ";
        l0[6] = "0123456789ABCDEF"[(who >> 4) & 0x0F];
        l0[7] = "0123456789ABCDEF"[who & 0x0F];
        l0[8] = 0;
        oled_show_string(0, 0, l0);
    }
    oled_show_string(2, 0, icm_ok ? "COMM: OK  (E9)"   : "COMM: FAIL");
    oled_show_string(4, 0, "expect E9");
    oled_show_string(6, 0, "PB2-5:SPI  3V3:VCC");

    uart_putstr("\r\n=== ICM45686 TEST ===\r\n");
    uart_putstr(icm_ok ? "INIT: OK\r\n" : "INIT: FAIL\r\n");

    /* 通信通了：在 OLED 第 6 行显示实时角速度，转车能看到数值变化 = 彻底验证 */
    while (1) {
        if (icm_ok) {
            int16_t gz = icm45686_read_gyro_z();   /* 去零偏后的 LSB */
            char l6[17] = "GZ:        ";
            /* 显示十进制 gz（约 -32768~32767，静止应近 0）*/
            int16_t v = gz;
            char tmp[8];
            uint8_t tn = 0;
            bool neg = v < 0;
            if (neg) v = -v;
            if (v == 0) tmp[tn++] = '0';
            while (v > 0 && tn < 7) { tmp[tn++] = '0' + (v % 10); v /= 10; }
            uint8_t n = 4;
            if (neg) l6[n++] = '-';
            while (tn > 0 && n < 16) l6[n++] = tmp[--tn];
            while (n < 16) l6[n++] = ' ';
            l6[n] = 0;
            oled_show_string(6, 0, l6);
        }
        delay_cycles(CPUCLK_FREQ / 10);   /* 100ms 刷一次 */
    }
}

#else /* ICM_TEST_MODE == 0 — 正常循迹模式 */

/*===========================================================================
 * 全局诊断变量 (非 static，方便调试器直接查看)
 *===========================================================================*/
int32_t gMotor1TotalPulses = 0;   /* 电机1（右）累计脉冲 */
int32_t gMotor2TotalPulses = 0;   /* 电机2（左）累计脉冲 */
uint32_t gVmMilliVolts = 0;       /* 最近一次 VM 电压 (mV) */
float gLastPositionIndex = 0.0f;  /* 最近一次线位置 (换算到 -5.5~+5.5) */
bool gLastPositionValid = false;  /* 灰度数据是否有效 */
bool gSystemRunning = false;      /* S2 紧急停车用：true=跑，false=停 */

/*===========================================================================
 * 辅助: 一行 OLED 状态提示（固定 16 字符，左对齐补空格）
 * 用于上电分阶段诊断——任何后续初始化卡死，也能从 OLED 看到停在哪一步。
 *===========================================================================*/
static void oled_status(uint8_t page, const char *msg)
{
    char line[17];
    uint8_t i = 0;
    while (i < 16 && msg[i]) { line[i] = msg[i]; i++; }
    while (i < 16) line[i++] = ' ';
    line[i] = 0;
    oled_show_string(page, 0, line);
}

/*===========================================================================
 * 辅助: sensor_calc_position 返回 int16_t (0.01°单位), 换算到 float 位置
 * weight_i = i - 5.5 → position = sum*50, 所以 posIndex = position / 550.0f * 5.5f
 * 简化: posIndex = (float)position * (5.5f / 550.0f) = (float)position / 100.0f
 *===========================================================================*/
static float sensorPositionToIndex(int16_t position)
{
    return (float)position / 100.0f;
}

/*===========================================================================
 * 辅助: 按线位置(|positionIndex|)查表得舵机脉宽 —— 精确点位标定版
 *
 *  右舵点位(顺时针, 实车标定):
 *    探头6(|pos|≈0.5) 1500μs · 7(1.5) 1570μs · 8(2.5) 1620μs · 9(3.5) 1710μs
 *  左舵对称: 探头5 1500 · 4 1430 · 3 1380 · 2 1290
 *
 *  |pos|≤0.5 死区回中 1500;死区外按相邻探头点位分段线性插值(连续平滑);
 *  超出最外探头(≥3.5)钳到端点 1710(右)/1290(左),不超出机械范围。
 *===========================================================================*/
static uint16_t pulseFromAbsPosition(float absPosition)
{
    /* 锚点: {absPosition, 脉宽μs} —— 与上表一一对应 */
    static const float anchor_pos[4] = { 0.5f, 1.5f, 2.5f, 3.5f };
    static const uint16_t anchor_us[4] = { 1500u, 1570u, 1620u, 1710u };

    if (absPosition <= anchor_pos[0]) {
        return 1500u;                       /* 死区/中心 → 回中 */
    }
    for (uint8_t i = 1; i < 4; i++) {
        if (absPosition <= anchor_pos[i]) {
            /* 落在 [i-1, i] 区间, 线性插值 */
            float frac = (absPosition - anchor_pos[i - 1])
                       / (anchor_pos[i] - anchor_pos[i - 1]);
            return (uint16_t)((float)anchor_us[i - 1]
                              + frac * (float)(anchor_us[i] - anchor_us[i - 1]));
        }
    }
    return anchor_us[3];                    /* 超出最外探头 → 钳到端点 1710 */
}

/*===========================================================================
 * 辅助: 把行驶时间 (ms) 显示成 "MM:SS.D" (分:秒.十分位)
 *   run_ms 由主循环按 5ms/tick 累加，停车时冻结不涨。
 *   6x8 字体每字符 6 列，"MM:SS.D" 共 7 字符 = 42 列，
 *   128 列屏居中起始列 = (128-42)/2 = 43。
 *===========================================================================*/
static void oled_show_time(uint32_t run_ms)
{
    uint32_t total_ds = run_ms / 100;      /* 总十分之一秒 */
    uint32_t d   = total_ds % 10;          /* 十分位       */
    uint32_t sec = (total_ds / 10) % 60;   /* 秒           */
    uint32_t min = (total_ds / 600);       /* 分           */
    if (min > 99) min = 99;                /* 防溢出，封顶 99:59.9 */

    char t[8];
    t[0] = '0' + (char)(min / 10);
    t[1] = '0' + (char)(min % 10);
    t[2] = ':';
    t[3] = '0' + (char)(sec / 10);
    t[4] = '0' + (char)(sec % 10);
    t[5] = '.';
    t[6] = '0' + (char)d;
    t[7] = '\0';
    oled_show_string(3, 43, t);            /* 第3页(屏幕纵向居中), 居中列 */
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    /*═══════════════════════════════════════════════════════════════
     * 阶段 0: 硬件初始化
     *   ★ OLED 最先点亮——后续任何初始化卡死都能看到停在哪一步，
     *     用来二分定位"OLED 黑屏"是代码问题还是硬件/接线问题。
     *═══════════════════════════════════════════════════════════════*/
    SYSCFG_DL_init();
    oled_init();                       /* 第一时间点亮 OLED */
    oled_status(0, "BOOT");

    /*--- 电机/舵机/编码器/开关/电压 ---*/
    Motor_init();
    Steering_init();
    Encoder_init();
    StartSwitch_init();
    VmSense_init();
    oled_status(0, "INIT PERIPH");

    /*--- 灰度传感器 ---*/
    sensor_init();

    /* ★ UART RX 中断【暂不使能】——延后到所有外设初始化完成后再开。
     * 根因：传感器模块上电瞬间会在 TX 线上发垃圾/拉电平，若此时 UART
     * 中断已开，会触发 Overrun 等错误把 UART 锁死，导致 RX 拔着时永远
     * 收不到数据（RX 拔掉则垃圾进不来、初始化干净）。延后使能 + 清错误
     * 标志，让上电垃圾被丢弃，UART 干净就绪后再接收。 */

    /*--- ICM45686 初始化 + WHO_AM_I 自检 (小车须静止) ---*/
    oled_status(0, "INIT ICM...");
    bool icm_ok = icm45686_init();

    /*--- 循迹控制器 ---*/
    line_track_init();

    /*═══════════════════════════════════════════════════════════════
     * 阶段 0.5: ICM 自检结果上屏
     *═══════════════════════════════════════════════════════════════*/
    if (icm_ok) {
        extern uint8_t g_spi_err_count;
        char line0[18] = "ICM ERR   /100    ";
        line0[7]  = '0' + (g_spi_err_count / 10) % 10;
        line0[8]  = '0' + g_spi_err_count % 10;
        if (g_spi_err_count < 10) line0[7] = ' ';
        oled_show_string(0, 0, line0);
    } else {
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
     *═══════════════════════════════════════════════════════════════*/
    uart_putstr("SELFCHECK START\r\n");

    uint16_t wait_ms = 0;
    uint16_t selfchk = 0;

    while (wait_ms < POWERON_DELAY_MS) {
        delay_cycles(CPUCLK_FREQ / 200);
        wait_ms += 5;
        selfchk++;

        if (selfchk >= SELFCHECK_TICKS) {
            selfchk = 0;
            uart_pid_send_selfcheck();
        }
    }

    uart_putstr("SELFCHECK DONE\r\n");
    uart_putstr("TRACK\r\n");

    /*═══════════════════════════════════════════════════════════════
     * ★ 在此使能 UART RX 中断（所有外设已初始化 + 2s 自检已过，
     *   传感器模块早已上电稳定）。
     *   冲洗 UART：丢弃上电瞬间传感器发的垃圾数据、清掉所有错误标志
     *   （Overrun/Framing/Parity）和挂起的中断，确保 UART 干净就绪后再
     *   开 RX 中断接收正式数据。这是解决"RX 不拔就收不到数据"的关键。
     *═══════════════════════════════════════════════════════════════*/
    while (!DL_UART_isRXFIFOEmpty(PID_UART_INST)) {
        (void)DL_UART_receiveData(PID_UART_INST);   /* 排空 RX FIFO 里的上电垃圾 */
    }
    DL_UART_clearInterruptStatus(PID_UART_INST,
        DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_INTERRUPT_OVERRUN_ERROR | DL_UART_INTERRUPT_FRAMING_ERROR |
        DL_UART_INTERRUPT_PARITY_ERROR | DL_UART_INTERRUPT_BREAK_ERROR);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    DL_UART_enableInterrupt(PID_UART_INST,
        DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_INTERRUPT_OVERRUN_ERROR);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);
    uart_putstr("UART RX ENABLED\r\n");

    /*═══════════════════════════════════════════════════════════════
     * 阶段 2: 等待 S2 启动 — OLED 只显示行驶时间
     *   按一次 S2 开始跑并从 0 计时；再按一次停车并冻结时间显示。
     *═══════════════════════════════════════════════════════════════*/
    gSystemRunning = false;            /* ★ 上电不自动跑，等按 S2 */
    oled_clear();
    oled_show_time(0);                 /* 初始显示 00:00.0，等待启动 */

    uint32_t run_ms = 0;               /* 行驶累计时间 (ms)，停车冻结 */
    uint16_t tick = 0;
    uint16_t vmSenseTicks = 0;
    int16_t  yaw = 0;
    int16_t  gyr_filt = 0;

    /* 丢线冻结: 记录最后一次实际下发的左右轮速，丢线时原样复现 */
    int16_t last_left_pct  = 0;
    int16_t last_right_pct = 0;

    /* 诊断统计: 滑动记录 ICM raw 的最大/最小值 */
    int16_t d_min = 32000;
    int16_t d_max = -32000;
    uint16_t stat_tick = 0;

    /* 自适应卡尔曼滤波陀螺 Z 轴角速度 */
    kf1_t kf_gyro;
    kalman1_init_adaptive(&kf_gyro, 0.5f, 0.5f, 20.0f);

    while (1) {
        /*=== S2 启停开关：按一次启动并从0计时，再按停车并冻结时间 ===*/
        if (StartSwitch_consumeToggleEvent()) {
            gSystemRunning = !gSystemRunning;
            if (!gSystemRunning) {
                Steering_holdCenter();
                line_track_stop();
                oled_show_time(run_ms);   /* 停车：立即刷新，冻结最终时间 */
            } else {
                run_ms = 0;               /* 启动：计时清零 */
                oled_show_time(run_ms);
            }
        }

        /*=== 读编码器增量 ===*/
        int32_t motor1Delta = Encoder_getMotor1DeltaAndClear();
        int32_t motor2Delta = Encoder_getMotor2DeltaAndClear();
        gMotor1TotalPulses += motor1Delta;
        gMotor2TotalPulses += motor2Delta;
        g_enc_left_count  += motor2Delta;
        g_enc_right_count += motor1Delta;

        /*=== VM 电压采样 (每 0.5s) ===*/
        vmSenseTicks++;
        if (vmSenseTicks >= VM_SENSE_PERIOD_TICKS) {
            vmSenseTicks = 0;
            gVmMilliVolts = VmSense_getVoltageMilliVolts();
        }

        /*=== 停止状态：只推进舵机，不跑控制逻辑，时间冻结不涨 ===*/
        if (!gSystemRunning) {
            Steering_tick();
            delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
            continue;
        }

        /*=== 行驶计时累加 (每 tick = 5ms) ===*/
        run_ms += 5;

        /*=== 读灰度传感器位置 ===
         * sensor_calc_position() 返回 int16_t position (范围约 -550~+550)
         * 转为 float positionIndex (范围约 -5.5~+5.5) */
        int16_t position = sensor_calc_position();

        /*=== 舵机 + 后轮协同 ===
         *   舵机: 全程按位置查表纠偏(6/7/8/9=1500/1570/1620/1710μs, 左舵对称)
         *   电机: 仅探头2/9(最外侧急弯)枢轴转 内0/外60；
         *         探头3/4/5/6/7/8 两轮同速 LINE_BASE_SPEED、不差速，转向全靠舵机
         *   全白丢线 → 轮速冻结 + 右舵救线1720μs */
        bool left_outer  = sensor_get_raw(2);
        bool right_outer = sensor_get_raw(9);
        bool left_arc   = left_outer;    /* 左弧线: 仅探头2(急弯才枢轴转) */
        bool right_arc  = right_outer;   /* 右弧线: 仅探头9 */

        if (left_outer && right_outer) {
            /* 两侧急弯同时触发（十字/T 字/全黑）→ 当作直行，回中 + 两轮同速 */
            Steering_holdCenter();
            Motor_setSpeed(LINE_BASE_SPEED, LINE_BASE_SPEED);
            g_telem_left  = LINE_BASE_SPEED;
            g_telem_right = LINE_BASE_SPEED;
            last_left_pct  = LINE_BASE_SPEED;
            last_right_pct = LINE_BASE_SPEED;
        } else if (sensor_is_lost()) {
            /* 全白丢线 → 轮速冻结(复现上次有效输出)；舵机按丢线方向救线：
             *   右舵丢线(车头已右偏,顺时针) → 舵机打满右满舵(1720μs)把线找回来；
             *   左舵丢线/从未识别到线    → 维持上次目标脉宽(天然冻结)。 */
            gLastPositionValid = false;
            Motor_setSpeed(last_left_pct, last_right_pct);
            g_telem_left  = last_left_pct;
            g_telem_right = last_right_pct;
            /* 用丢线前最后一个有效位置判定方向 */
            if (gLastPositionIndex > 0.0f) {
                Steering_setPulseUs(LOSS_RIGHT_FULL_US);   /* 右舵丢线 → 右满舵救线 */
            }
            /* 左舵丢线: 舵机不碰, Steering_tick 维持上次目标脉宽, 天然冻结 */
        } else {
            /* === 正常循迹 === */
            float positionIndex = sensorPositionToIndex(position);
            gLastPositionIndex = positionIndex;
            gLastPositionValid = true;

            /* 舵机: 按线位置精确查表(见 pulseFromAbsPosition)。
             * |pos|≤0.5 回中;死区外按 6/7/8/9 = 1500/1570/1620/1710μs 分段插值。
             * 左舵(positionIndex<0)对称到 1500/1430/1380/1290μs。 */
            float absPosition = (positionIndex < 0.0f) ? -positionIndex : positionIndex;
            uint16_t pulseUs = pulseFromAbsPosition(absPosition);
            if (positionIndex < 0.0f) {
                /* 左舵: 关于 1500μs 镜像 (右舵增量变左舵减量) */
                pulseUs = (uint16_t)(1500u + 1500u - pulseUs);
            }
            Steering_setPulseUs(pulseUs);

            /* 电机: 全程两轮同速 LINE_BASE_SPEED、不差速，转向 100% 靠舵机摆动纠偏。
             *       (探头2/9 不再枢轴转，与直道同速；丢线时冻结 last_*_pct)
             * 每个分支下发后更新 last_*_pct，供丢线冻结复现 */
            if (left_arc && right_arc) {
                /* 两侧同时（十字边缘）→ 当作直行，两轮同速 */
                Motor_setSpeed(LINE_BASE_SPEED, LINE_BASE_SPEED);
                g_telem_left  = LINE_BASE_SPEED;
                g_telem_right = LINE_BASE_SPEED;
                last_left_pct  = LINE_BASE_SPEED;
                last_right_pct = LINE_BASE_SPEED;
            } else if (left_arc) {
                Motor_setSpeed(LINE_BASE_SPEED, LINE_BASE_SPEED);  /* 左急弯: 两轮同速,舵机纠偏 */
                g_telem_left  = LINE_BASE_SPEED;
                g_telem_right = LINE_BASE_SPEED;
                last_left_pct  = LINE_BASE_SPEED;
                last_right_pct = LINE_BASE_SPEED;
            } else if (right_arc) {
                Motor_setSpeed(LINE_BASE_SPEED, LINE_BASE_SPEED);  /* 右急弯: 两轮同速,舵机纠偏 */
                g_telem_left  = LINE_BASE_SPEED;
                g_telem_right = LINE_BASE_SPEED;
                last_left_pct  = LINE_BASE_SPEED;
                last_right_pct = LINE_BASE_SPEED;
            } else {
                /* 非弧线(直线/过渡区): 两轮同速、不差速，转向只靠舵机 */
                Motor_setSpeed(LINE_BASE_SPEED, LINE_BASE_SPEED);
                g_telem_left  = LINE_BASE_SPEED;
                g_telem_right = LINE_BASE_SPEED;
                last_left_pct  = LINE_BASE_SPEED;
                last_right_pct = LINE_BASE_SPEED;
            }
        }

        /*=== ICM Yaw 累加 ===*/
        yaw = icm45686_get_yaw();

        /*=== 陀螺角速度卡尔曼滤波 ===*/
        gyr_filt = (int16_t)kalman1_update_adaptive(&kf_gyro,
            (float)icm45686_read_gyro_z());

        /*=== 滑动统计 ICM raw min/max ===*/
        {
            uint8_t hi, lo;
            int16_t be = icm45686_diag_read_z(&hi, &lo);
            int16_t gz = be - icm45686_diag_get_bias();
            if (gz < d_min) d_min = gz;
            if (gz > d_max) d_max = gz;
        }

        /*=== 舵机平滑步进 ===*/
        Steering_tick();

        /*=== OLED 行驶计时 + UART 遥测 (每 100ms) ===
         * OLED 只显示行驶时间 MM:SS.D，其余信息全部移除。
         * UART 遥测保留（PB6-TX 上位机仍可看轮速/位置）。 */
        tick++;
        if (tick >= TIME_DISPLAY_TICKS) {
            tick = 0;
            uart_pid_send_telemetry();
            oled_show_time(run_ms);
        }

        /*=== ICM 统计 (每 1s) ===*/
        stat_tick++;
        if (stat_tick >= STAT_DISPLAY_TICKS) {
            stat_tick = 0;
            d_min = 32000;
            d_max = -32000;
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
    }
}

#endif /* ICM_TEST_MODE */
