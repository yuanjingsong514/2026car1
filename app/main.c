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
 * 分区边界策略（偏线性版）
 *  - 直线区(探头5/6, |positionIndex|≤MIDDLE_ZONE)：舵机固定 1480μs，PD 差速
 *  - 过渡区(探头3/4/7/8)：舵机按位置线性介入，PD 差速
 *  - 急弯区(探头2/9)：舵机固定(1025/1800μs) + 电机枢轴转
 *  MIDDLE_ZONE=0.5: 纯5/6(|index|≈0.5)回中1500μs；
 *  MAX=2.2: 探头3/4 自动减少(3≈1206/4≈1355)，3↔8跨度约470μs
 *===========================================================================*/
#define GRAYSCALE_MIDDLE_ZONE_MAX_ABS_POSITION 0.5f
#define GRAYSCALE_MAX_ABS_POSITION 2.2f   /* 调小=舵机更早更狠介入（pos到2.2满舵）★ 实车调 */

/*===========================================================================
 * 舵机 + 后轮差速协同循迹策略（按探头分区）
 *
 *  探头编号（站在车后往前看）：0=车最左 ... 5,6=中间 ... 11=车最右
 *   - 急弯区（探头 0/1/2 / 9/10/11）：舵机打满 + 内轮锁死0 + 外轮加速
 *   - 过渡区（探头 3/4 / 7/8）：舵机按位置加强介入 + 后轮 PD 差速
 *   - 直线区（探头 5/6）：舵机滤掉回中 + 后轮 PD 差速
 *
 *  外侧打死转弯时的后轮速度（百分比）：
 *   - 急弯枢轴转：内侧轮锁死 0 当支点，外侧轮加速到 OUTER_WHEEL_PCT 推车转向
 *   - INNER=0 是自由滑行(两路PWM都0)，不是反转刹车；要更激进可改负值
 *===========================================================================*/
#define OUTER_WHEEL_PCT        60      /* 急弯外圈轮速度%（>base 40，加速推转向）*/
#define INNER_WHEEL_PCT        -35     /* 急弯内圈轮速度% = -35 强制动当锚点(几乎锁死)*/
#define INNER_WHEEL_PCT_LEFT   -35     /* 左转内轮=左轮，同样 -35 强制动       */
#define ARC_OUTER_PCT          55      /* 探头3/4 弧线枢轴左转的外轮(右轮)速度% */

/* 急弯舵机角度（-1~+1，绝对值<1 表示不打满，往中位回一点）。
 * 探头9 右急弯收 0.85: 右满舵 1800→1725μs，回退约 15%。
 * 探头2 左急弯用直接脉宽 LEFT_SHARP_PULSE_US，可比打满(1000μs)再多打一点。 */
#define SHARP_TURN_STEER       0.85f
#define LEFT_SHARP_PULSE_US    1000u   /* 探头2 左急弯目标脉宽(μs)，=左满舵 */
#define S3_PULSE_US            1170u   /* 探头3 固定脉宽 */
#define S4_PULSE_US            1300u   /* 探头4 固定脉宽 */
#define RIGHT_SHARP_PULSE_US   1800u   /* 探头9 右急弯目标脉宽(μs)，=右满舵 */

/*===========================================================================
 * 全局缓冲区 (static 避免栈溢出)
 *===========================================================================*/
static char g_ob[26];          /* OLED 格式化缓冲区 (行0用到24字节)    */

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
     * 阶段 2: 循迹运行 — 上电自检结束后自动开始
     *   S2 仍可用：运行中按 S2 紧急停车，再按恢复。
     *═══════════════════════════════════════════════════════════════*/
    gSystemRunning = true;             /* ★ 上电自动跑（无需按 S2） */
    uint16_t tick = 0;
    uint16_t vmSenseTicks = 0;
    int16_t  yaw = 0;
    int16_t  gyr_filt = 0;

    /* 诊断统计: 滑动记录 ICM raw 的最大/最小值 */
    int16_t d_min = 32000;
    int16_t d_max = -32000;
    uint16_t stat_tick = 0;

    /* 自适应卡尔曼滤波陀螺 Z 轴角速度 */
    kf1_t kf_gyro;
    kalman1_init_adaptive(&kf_gyro, 0.5f, 0.5f, 20.0f);

    while (1) {
        /*=== S2 启停开关（运行中紧急停车 / 恢复）===*/
        if (StartSwitch_consumeToggleEvent()) {
            gSystemRunning = !gSystemRunning;
            if (!gSystemRunning) {
                Steering_holdCenter();
                line_track_stop();
                oled_status(0, "STOPPED  S2:GO");
            } else {
                oled_status(0, "RUN");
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

        /*=== 停止状态：只推进舵机，不跑控制逻辑 ===*/
        if (!gSystemRunning) {
            Steering_tick();
            delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
            continue;
        }

        /*=== 读灰度传感器位置 ===
         * sensor_calc_position() 返回 int16_t position (范围约 -550~+550)
         * 转为 float positionIndex (范围约 -5.5~+5.5) */
        int16_t position = sensor_calc_position();

        /*=== 舵机 + 后轮差速协同（偏线性版）===
         *   舵机: 探头2/3/4/9 固定脉宽；探头5/6 回中1500μs；探头7/8 位置线性
         *   电机: 探头2 枢轴(右60)/探头3/4 枢轴(右55)/探头9 枢轴(左60)；其余 PD 差速
         *   全白丢线 → line_track_run() 内部冻结上次有效输出 */
        bool left_outer  = sensor_get_raw(2);
        bool right_outer = sensor_get_raw(9);
        bool s3 = sensor_get_raw(3);   /* 探头3: 电机也走枢轴左转(与探头2同) */
        bool s4 = sensor_get_raw(4);   /* 探头4: 舵机固定脉宽 */

        if (left_outer && right_outer) {
            /* 两侧急弯同时触发（十字/T 字/全黑）→ 当作直行，回中 */
            Steering_holdCenter();
            line_track_run();
        } else if (sensor_is_lost()) {
            /* 全白丢线 → 冻结上次输出 */
            gLastPositionValid = false;
            line_track_run();
        } else {
            /* === 正常循迹 === */
            float positionIndex = sensorPositionToIndex(position);
            gLastPositionIndex = positionIndex;
            gLastPositionValid = true;

            /* 舵机: 探头2/3/4/5/6/9 各自固定脉宽；仅 7/8 走位置线性 */
            /* 舵机: 探头2/3/4/9 固定脉宽；探头5/6 回中1500μs；仅7/8 走位置线性 */
            if (left_outer) {
                Steering_setPulseUs(LEFT_SHARP_PULSE_US);    /* 探头2: 1000μs 左满舵 */
            } else if (right_outer) {
                Steering_setPulseUs(RIGHT_SHARP_PULSE_US);   /* 探头9: 1800μs 右满舵 */
            } else if (s3) {
                Steering_setPulseUs(S3_PULSE_US);            /* 探头3: 1170μs */
            } else if (s4) {
                Steering_setPulseUs(S4_PULSE_US);            /* 探头4: 1300μs */
            } else if (sensor_get_raw(5) || sensor_get_raw(6)) {
                Steering_holdCenter();                       /* 直线区(5/6): 回中 1500μs */
            } else {
                /* 仅探头7/8(或更靠右)走位置线性 */
                float absPosition = (positionIndex < 0.0f) ? -positionIndex : positionIndex;
                float t = (absPosition - GRAYSCALE_MIDDLE_ZONE_MAX_ABS_POSITION)
                    / (GRAYSCALE_MAX_ABS_POSITION - GRAYSCALE_MIDDLE_ZONE_MAX_ABS_POSITION);
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                Steering_setAngle((positionIndex < 0.0f) ? -t : t);
            }

            /* 电机: 探头2 枢轴左转(右轮60) / 探头3/4 枢轴左转(右轮55) /
             *       探头9 枢轴右转(左轮60) / 其余 PD 差速 */
            if (left_outer) {
                Motor_setSpeed(INNER_WHEEL_PCT_LEFT, OUTER_WHEEL_PCT);  /* 探头2: 左-35/右60 */
                g_telem_left  = INNER_WHEEL_PCT_LEFT;
                g_telem_right = OUTER_WHEEL_PCT;
            } else if (s3 || s4) {
                Motor_setSpeed(INNER_WHEEL_PCT_LEFT, ARC_OUTER_PCT);    /* 探头3/4: 左-35/右55 */
                g_telem_left  = INNER_WHEEL_PCT_LEFT;
                g_telem_right = ARC_OUTER_PCT;
            } else if (right_outer) {
                Motor_setSpeed(OUTER_WHEEL_PCT, INNER_WHEEL_PCT);
                g_telem_left  = OUTER_WHEEL_PCT;
                g_telem_right = INNER_WHEEL_PCT;
            } else {
                line_track_run();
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

        /*=== OLED + 遥测 (每 200ms) ===*/
        tick++;
        if (tick >= OLED_TELEM_TICKS) {
            tick = 0;
            uart_pid_send_telemetry();

            /* OLED 第0行: 左右轮速度% + 位置
             *   L:+045 R:+045 P:+0550
             *   速度即 Motor_setSpeed 的百分比目标值，位置是灰度加权(±550) */
            g_ob[0]='L'; g_ob[1]=':';
            fmt_i16(g_ob + 2, g_telem_left);   g_ob[7]=' ';
            g_ob[8]='R'; g_ob[9]=':';
            fmt_i16(g_ob + 10, g_telem_right); g_ob[15]=' ';
            g_ob[16]='P'; g_ob[17]=':';
            fmt_i16(g_ob + 18, g_telem_pos);   g_ob[23]=0;
            oled_show_string(0, 0, g_ob);

            /* OLED 第2行: 12路灰度传感器实时黑白条
             *   S:[###..####..]
             *   # = 检测到黑线，. = 白。探头0(左)~11(右) 从左到右排列
             *   一眼看出黑线在车的哪个位置、压了几路 */
            g_ob[0]='S'; g_ob[1]=':'; g_ob[2]='[';
            for (uint8_t i = 0; i < 12; i++) {
                g_ob[3 + i] = sensor_get_raw(i) ? '#' : '.';
            }
            g_ob[15]=']'; g_ob[16]=' '; g_ob[17]='n';
            g_ob[18]=':';
            g_ob[19] = '0' + (sensor_get_black_count() / 10) % 10;
            g_ob[20] = '0' + sensor_get_black_count() % 10;
            g_ob[21]=0;
            oled_show_string(2, 0, g_ob);

            /* OLED 第4行: ★ 传感器诊断计数（排查全白问题，修好后换回编码器）
             *   B:字节总数 F:成功帧 X:失败帧 L:最近字节(十六进制)
             *   B=0 → 中断没触发（接线/波特率）；B涨F=0 → 收到但解析失败 */
            extern volatile uint32_t g_rx_byte_total;
            extern volatile uint32_t g_rx_frame_ok;
            extern volatile uint32_t g_rx_frame_fail;
            extern volatile uint8_t  g_rx_last_byte;
            g_ob[0]='B'; g_ob[1]=':';
            fmt_i32(g_ob + 2, (int32_t)g_rx_byte_total);   g_ob[8]=' ';
            g_ob[9]='F'; g_ob[10]=':';
            fmt_i32(g_ob + 11, (int32_t)g_rx_frame_ok);    g_ob[17]=' ';
            g_ob[18]='L'; g_ob[19]=':';
            g_ob[20]="0123456789ABCDEF"[(g_rx_last_byte>>4)&0xF];
            g_ob[21]="0123456789ABCDEF"[g_rx_last_byte&0xF];
            g_ob[22]=0;
            oled_show_string(4, 0, g_ob);

            /* OLED 第6行: 陀螺 DPS + VM 电压 */
            g_ob[0]='G'; g_ob[1]=':';
            fmt_fix1(g_ob + 2, (int16_t)((int32_t)icm45686_read_gyro_z() * 10 / 131));
            g_ob[8]=' '; g_ob[9]='V'; g_ob[10]=':';
            {
                uint32_t v = gVmMilliVolts / 100;
                g_ob[11] = '0' + (v / 100) % 10;
                g_ob[12] = '0' + (v / 10) % 10;
                g_ob[13] = '.';
                g_ob[14] = '0' + (v % 10);
                g_ob[15] = 'V'; g_ob[16] = ' '; g_ob[17] = 0;
            }
            oled_show_string(6, 0, g_ob);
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
