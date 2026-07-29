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
#include "drive_control.h"
#include <math.h>

/*===========================================================================
 * 配置
 *===========================================================================*/
#define ICM_TEST_MODE           0       /* 1=ICM独立测试, 0=正常循迹模式   */
#define OLED_TEST_MODE          0       /* 1=OLED纯点灯诊断, 0=正常循迹    */
#define POWERON_DELAY_MS        2000    /* 上电等待时间 (ms)              */

/* 主循环周期：20ms (50Hz)——与参考工程 ackermann_car 一致，drive_control.c
 * 的 ramp/堵转补偿常量按此周期标定，直接照搬无需换算。 */
#define CONTROL_LOOP_DELAY_CYCLES (CPUCLK_FREQ / 50)

/* VM 电压采样周期：每 25 个 tick (0.5s) 测一次 */
#define VM_SENSE_PERIOD_TICKS 25u

/* OLED 遥测周期：每 40 个 tick (200ms) */
#define OLED_TELEM_TICKS 40u

/* 自检周期：每 100 个 tick (500ms) */
#define SELFCHECK_TICKS 100u

/*===========================================================================
 * 12路灰度传感器 — 中间/外侧分区边界
 *
 * |pos| ≤ MIDDLE_ZONE        → 直线死区，舵机保持中位，两轮同速
 * MIDDLE_ZONE < |pos| ≤ FULL → 转弯区，线性插值到满舵
 * |pos| > STEER_FULL_POS     → 直接满舵（clip）
 *
 * ★ STEER_FULL_POS 是关键调参点：
 *   参考工程把满舵 pos 设为 5.5（最外侧探头才满舵），适合前瞻距离大的安装。
 *   前瞻距离短时，直角弯常见 |pos| 只到 1.5~2.5，满舵阈值必须相应压低。
 *   目前设 1.5：|pos|=0.75→50%, |pos|=1.0→67%, |pos|≥1.5→100%（实车"还转不过来"
 *   从 2.0 压低到 1.5，更早打满舵，丢线满锁兜底直角弯）。
 *   若直线上还在左右震荡，适当调大（2.0）；若还转不过来，调小（1.0）。
 *===========================================================================*/
#define GRAYSCALE_MIDDLE_ZONE_MAX_ABS_POSITION  0.5f   /* 直线死区上限 */
#define GRAYSCALE_MAX_ABS_POSITION              5.5f   /* 传感器物理范围（不变）*/
#define STEER_FULL_ABS_POSITION                 2.8f   /* 达到此 pos 即满舵 ★ 调大=转向更柔(KP更小)。2.8介于2.5(猛)和3.0(柔)之间 */

/*===========================================================================
 * 区域互斥控制分界（用户需求：中间 2 路差速，其余 6 路舵机）
 *   |pos| ≤ ZONE_THRESHOLD → 中间 2 路(5,6)亮 → 差速区：后轮差速，舵机回中
 *   |pos| >  ZONE_THRESHOLD → 其余 6 路亮   → 舵机区：舵机 PD 转向，后轮同速
 * 0.5 对应中间 2 路(5,6) 与外侧(4,7) 的分界（探头5右边缘≈-0.5、6右边缘≈+0.5）。
 *
 * ★ 差速区不用 DriveControl（它 |pos|≤0.5 是同速死区），直接自算左右轮速：
 *     ratio = |pos| / ZONE_THRESHOLD ∈ [0,1]
 *     inner = BASE × (1 - ratio)   （正中=BASE，最偏=0 停转）
 *     outer = BASE                  （恒定基础速度）
 *   ZONE_BASE_PCT=40 对齐 DriveControl 直行档。 */
#define ZONE_THRESHOLD                         0.5f
#define ZONE_BASE_PCT                          60      /* 差速区基础速度%（外侧轮恒定值）★ 实车调 */

/* 舵机 PD 控制的 D 项增益（P 项就是上面的线性插值 STEER_FULL 映射）。
 * D 项 = STEER_KD × dpos（每 20ms 位置变化量），加到 steer_p 上抑制过冲。
 *   - 直线小偏移快速修正时，dpos 大，D 项加大阻尼 → 不游龙
 *   - 缓慢弯道 dpos 小，D 项几乎不影响 → 不影响正常转弯
 * 调参：直线还游龙 → 加大（0.4）；转弯发顿/迟钝 → 减小（0.2）。无实测依据，起始 0.3。 */
#define STEER_KD                                0.3f   /* 舵机 D 项增益 ★ 实车调 */

/*===========================================================================
 * 循迹策略 — 阿克曼车，舵机 PD + 后轮开环查表（折中方案）
 *
 * ★ 阿克曼底盘核心原则：
 *   前轮舵机是转向主力，后轮只做协调差速（不反转驱动，避免同轴拖擦）。
 *   后轮差速交给 drive_control.c 的 DriveControl_tick()：
 *     转弯（|pos| > 0.5）：外轮 55%、内轮 0%（被拖空转时反向刹车制动，不持续反转）
 *     直线（|pos| ≤ 0.5）：两轮 40%（同速）
 *   电机输出经 ramp 平滑（升 15/降 60 每 20ms tick）。
 *
 * 舵机控制律（main.c 内联 PD）：
 *   P 项：|pos| ≤ 0.5 → 0；|pos| ∈ (0.5, STEER_FULL_ABS_POSITION] → 线性 0→±1；
 *         |pos| > STEER_FULL_ABS_POSITION → ±1（满舵）
 *   D 项：STEER_KD × dpos（位置变化率），加到 P 项上，抑制直线过冲游龙
 *
 * ★ 左右轮物理不对称用 drive_control.c 的 LEFT_TRIM/RIGHT_TRIM 补偿
 *   （右轮电机较强，RIGHT_TRIM 设负值削弱，治逆时针外轮过快/冲出）。
 *
 * ★ 丢线处理（核心修复点）：
 *   丢线时不再保持丢线前那个可能只有半截的舵机角度，而是：
 *     丢线前转弯（曲率非0）→ Steering_lockMaxTurn() 直接打满锁
 *       （直角弯常在 pos 还小时就丢线，必须打满才能转过去）
 *     丢线前直行（曲率为0）→ Steering_holdCenter() 回中
 *   后轮差速同步走 DriveControl_tick() 的丢线分支（情况13/14）。
 *===========================================================================*/

/*===========================================================================
 * 丢线即停车 — 弧线赛道兜底保命
 *
 * 弧线赛道黑线连续不断，丢线即视为冲出赛道。为防传感器帧间抖动 / 瞬时
 *   全白误触发，给一小段容忍：连续丢线超过阈值才判定冲出并停车（舵机
 *   回中 + 后轮停）。不再做"满锁滑行兜底"——那是为直角弯/断线 gap 准备
 *   的，纯弧线用不到。
 *
 * 阈值 25 ticks × 20ms = 0.5s：足够滤掉帧间抖动，又能在真冲出后尽快停下。
 *   - 过弯时频繁误停（线太细/探头迟钝）→ 调大（如 50 = 1s）
 *   - 冲出后停车太慢、撞墙 → 调小（如 10 = 0.2s）
 *===========================================================================*/
#define LINE_LOST_TIMEOUT_TICKS    25    /* 连续丢线 = 25×20ms = 0.5s 即停车 ★ 可调 */

/*===========================================================================
 * 全局缓冲区 (static 避免栈溢出)
 *===========================================================================*/
static char g_ob[26];          /* OLED 格式化缓冲区 (行0用到24字节)    */

#if OLED_TEST_MODE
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
 * 调试模式：上电自检 2s 后直接循迹，一直跑（无按键启停、不停车）。
 *
 * 原第二问的 S2 状态机(PH_IDLE/PH_RUN/PH_DONE)、A 点横线检测(MARK_*)、
 * 计时停车逻辑已全部移除。需要恢复第二问完整版时，从 main.c 的历史
 * 版本（git 或备份）取回该状态机，并在循迹段加回横线检测分支即可。
 *===========================================================================*/

/*===========================================================================
 * 循迹控制状态（跨周期保持）
 *   s_lost_ticks      : 连续丢线计数（有线清零，丢线累加，达阈值停车）
 *   s_lost_state      : 0=循迹中 1=丢线保持 2=超时停车（OLED/遥测显示用）
 *
 * 丢线时不再"保持上次电机输出"——后轮差速由 DriveControl_tick() 的丢线
 * 分支（情况13/14）实时算，舵机由 lockMaxTurn/holdCenter 实时定，不再
 * 需要缓存上次输出的状态变量。
 *===========================================================================*/
static uint16_t s_lost_ticks = 0;
static uint8_t  s_lost_state = 0;

/* 舵机 PD 的 D 项状态：上一次有效位置（用于算位置变化率 dpos）。
 * D 项作用：位置快速变化时给转向加阻尼，抑制直线小偏移的过冲游龙。
 * 见 main.c 循迹段 steer_p 计算。 */
static float s_last_pd_pos = 0.0f;

/* DriveControl 实际下发的当前占空比（爬坡后），drive_control.c 定义，
 * main.c 读它更新遥测/OLED 显示。 */
extern int16_t gLeftCurrentPct;
extern int16_t gRightCurrentPct;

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
 *
 * 已废弃：主循环现在用"最大连通亮块质心"算法算 pos（根治线宽误触发游龙），
 * 不走 sensor_calc_position 也不走这个函数。
 * 保留函数体仅为历史参考，加 __attribute__((unused)) 抑制告警。
 *===========================================================================*/
static float sensorPositionToIndex(int16_t position) __attribute__((unused));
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

    /*--- 循迹控制器 ---*/
    line_track_init();

    /*═══════════════════════════════════════════════════════════════
     * 阶段 0.5: 循迹模式就绪提示
     *   （ICM45686 陀螺仪未接入循迹闭环，已从主循环移除。ICM 驱动仍保留
     *    在工程中，如需独立诊断陀螺仪可改用 ICM_TEST_MODE 宏打开。）
     *═══════════════════════════════════════════════════════════════*/
    oled_status(0, "LINE TRACK READY");
    oled_show_string(2, 0, "POS:              ");
    oled_show_string(4, 0, "BAT:              ");
    oled_show_string(6, 0, "SENSOR:           ");
    uart_putstr("LINE TRACK MODE\r\n");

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
     * 阶段 2: 第二问运行 — S2 启动 → 顺时针走一圈 → A 点停车 → 显示总时间
     *
     * ★ 调试模式（无按键、不停车）：上电自检 2s 后直接开始循迹，一直跑。
     *   去掉了 S2 启停、A 点横线检测、计时停车等第二问逻辑（调试用）。
     *═══════════════════════════════════════════════════════════════*/
    gSystemRunning = true;              /* 上电即跑，电机使能 */
    oled_status(0, "RUN ...");

    uint16_t tick = 0;
    uint16_t vmSenseTicks = 0;

    while (1) {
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

        /*=== 阿克曼循迹（完整对齐 ackermann_car）===
         * 读 12 路灰度 → 算连续位置 pos → 区域互斥控制（差速/舵机分区）。
         * 丢线时舵机按丢线前曲率决定满锁/回中，差速走 DriveControl 丢线分支。 */
        /* 1. 读 12 路原始状态 */
        uint8_t raw[12];
        uint8_t black_count = 0;
        for (uint8_t i = 0; i < 12; i++) {
            raw[i] = sensor_get_raw(i);
            if (raw[i]) black_count++;
        }

        /* 2. 用"最大连通亮块质心"算位置 pos，根治线宽误触发游龙：
         *
         * 老算法（简单加权平均 pos_sum/black_count）的缺陷：直线时中间
         * 探头 5、6 亮（pos≈0），但线宽一旦覆盖到外侧探头（比如 11 号），
         * pos 会被拉飞到 +1.83 → 超满舵阈值 → 舵机猛打 → 过冲 → 反向触发
         * → 游龙。这是"识别到外侧探头就开始游龙"的根因。
         *
         * 新算法：把连续相邻的亮探头归为一个"块"，取最长那块的质心当位置。
         *   - 直线：中间 5、6 是一块（长 2），外侧 11 是孤立另一块（长 1），
         *     取长块 5、6 → pos≈0，外侧 11 被忽略，不再游龙。
         *   - 真弯道：探头 7、8、9 连续亮成长块，取它 → pos 正确反映弯道。
         *   - 多块等长：取最靠近中心的那块（直线死区优先）。
         * 探头编号 0~11，质心 = 块内编号平均，再减 5.5 换算到 -5.5~+5.5。 */
        float pos = 0.0f;
        if (black_count > 0) {
            int bestStart = -1, bestLen = 0;   /* 最长连通块的起点和长度 */
            int curStart = -1, curLen = 0;     /* 当前正在扫描的连通块 */
            for (uint8_t i = 0; i < 12; i++) {
                if (raw[i]) {
                    if (curLen == 0) curStart = i;   /* 新块开始 */
                    curLen++;
                } else {
                    if (curLen > 0) {                /* 块结束，比较是否最长 */
                        /* 同长时取更靠近中心的块（|center-5.5| 小的优先），
                         * 保证直线死区不被等长的外侧块抢走 */
                        float curCenter = curStart + (curLen - 1) / 2.0f;
                        float bestCenter = (bestLen > 0) ? bestStart + (bestLen - 1) / 2.0f : curCenter;
                        float curDist = curCenter - 5.5f; if (curDist < 0) curDist = -curDist;
                        float bestDist = bestCenter - 5.5f; if (bestDist < 0) bestDist = -bestDist;
                        if (curLen > bestLen || (curLen == bestLen && curDist < bestDist)) {
                            bestLen = curLen; bestStart = curStart;
                        }
                    }
                    curLen = 0;
                }
            }
            /* 处理末尾最后一块（若 11 号亮，循环结束时不进 else 分支） */
            if (curLen > 0) {
                float curCenter = curStart + (curLen - 1) / 2.0f;
                float bestCenter = (bestLen > 0) ? bestStart + (bestLen - 1) / 2.0f : curCenter;
                float curDist = curCenter - 5.5f; if (curDist < 0) curDist = -curDist;
                float bestDist = bestCenter - 5.5f; if (bestDist < 0) bestDist = -bestDist;
                if (curLen > bestLen || (curLen == bestLen && curDist < bestDist)) {
                    bestLen = curLen; bestStart = curStart;
                }
            }
            /* 算最长块的质心，换算到 -5.5~+5.5 */
            if (bestLen > 0) {
                float blockCenter = bestStart + (bestLen - 1) / 2.0f;
                pos = blockCenter - 5.5f;
            }
        }

        if (black_count == 0) {
            /* ── 丢线处理：弧线赛道，丢线即视为冲出 ──
             * 给一小段容忍（LINE_LOST_TIMEOUT_TICKS，防传感器帧间抖动 / 瞬时
             *   全白误触发），超过即停车保命（舵机回中 + 后轮停）。容忍期内
             *   保持丢线前那一刻的舵机角度和差速，沿惯性滑过抖动。不再做
             *   "满锁滑行兜底"——那是为直角弯 / 断线 gap 准备的，纯弧线用不到。 */
            s_lost_ticks++;
            if (s_lost_ticks > LINE_LOST_TIMEOUT_TICKS) {
                s_lost_ticks = LINE_LOST_TIMEOUT_TICKS;  /* 饱和，防 uint16 回绕 */
            }

            if (s_lost_ticks < LINE_LOST_TIMEOUT_TICKS) {
                /* 容忍期内：舵机保持丢线前角度，差速走 DriveControl 丢线分支
                 * （用 gLastPositionIndex 维持惯性滑过抖动），不停车。 */
                DriveControl_tick(false, gLastPositionIndex, motor1Delta, motor2Delta);
                s_lost_state = 1;   /* 丢线容忍中 */
            } else {
                /* 超过容忍：判定冲出赛道，停车保命 */
                DriveControl_stop();
                Steering_holdCenter();
                s_lost_state = 2;   /* 冲出停车 */
            }
        } else {
            /* 有线：清丢线计数，正常循迹。pos 已在上面用"最大连通亮块质心"
             * 算好（根治线宽误触发游龙，见上面算法说明）。 */
            bool just_recovered = (s_lost_state != 0);  /* 是否刚从丢线恢复（D项用） */
            s_lost_ticks = 0;
            s_lost_state = 0;
            float abs_pos = (pos < 0.0f) ? -pos : pos;
            gLastPositionIndex = pos;
            g_telem_pos = (int16_t)(pos * 100.0f);

            /* ── 区域互斥控制（用户需求：中间 2 路差速，其余 6 路舵机）──
             * 有效探头 2~9（中间 8 路，0/1/10/11 已在 sensor.c 屏蔽）：
             *   中间 2 路 (5,6) 亮 → |pos| ≤ ZONE_THRESHOLD(0.5) → 差速区
             *   其余 6 路 (2,3,4 / 7,8,9)亮 → |pos| > ZONE_THRESHOLD → 舵机区
             *
             *   差速区：舵机回中，后轮自算差速（pos→diff→左右轮速）。
             *   舵机区：舵机 PD 打方向，后轮同速直行。
             *
             * ★ 差速区为何不用 DriveControl：它的查表 |pos|≤0.5 是"两轮同速"
             *   死区，没有差速效果。所以这里直接 Motor_setSpeed 自算差速。 */
            if (abs_pos <= ZONE_THRESHOLD) {
                /*── 差速区：内侧轮停转、外侧轮保持基础速度（非对称差速）──
                 * 用户需求：偏移越大内侧轮越慢，最偏时内侧轮完全停转(0%)，
                 *   外侧轮恒定基础速度，不反转不加速。
                 *
                 * ratio = |pos| / ZONE_THRESHOLD ∈ [0,1]：偏移占比
                 * inner = BASE × (1 - ratio)：正中时=BASE，最偏时=0（停转）
                 * outer = BASE：恒定基础速度
                 * pos>0(线在右) → 左轮=外(快)、右轮=内(慢) → 左快右慢 → 右转追线 */
                Steering_holdCenter();
                float ratio = abs_pos / ZONE_THRESHOLD;
                if (ratio > 1.0f) ratio = 1.0f;
                int16_t outer = ZONE_BASE_PCT;
                int16_t inner = (int16_t)(ZONE_BASE_PCT * (1.0f - ratio));
                int16_t left, right;
                if (pos >= 0.0f) {   /* 线在右 → 左外右内 */
                    left  = outer;
                    right = inner;
                } else {             /* 线在左 → 右外左内 */
                    right = outer;
                    left  = inner;
                }
                Motor_setSpeed(left, right);
                /* 同步 DriveControl 的当前占空比状态（供遥测/OLED 读）*/
                gLeftCurrentPct  = left;
                gRightCurrentPct = right;
            } else {
                /*── 舵机区：舵机 PD 转向，后轮同速直行 ——
                 * P 项：|pos| 从 ZONE_THRESHOLD 线性映射到满舵（STEER_FULL_ABS_POSITION）
                 * D 项：STEER_KD × dpos，抑制过冲。 */
                float t = (abs_pos - ZONE_THRESHOLD)
                        / (STEER_FULL_ABS_POSITION - ZONE_THRESHOLD);
                if (t > 1.0f) t = 1.0f;
                float steer_p = (pos < 0.0f) ? -t : t;
                float dpos = just_recovered ? 0.0f : (pos - s_last_pd_pos);
                steer_p += STEER_KD * dpos;
                if (steer_p > 1.0f) steer_p = 1.0f;
                if (steer_p < -1.0f) steer_p = -1.0f;
                Steering_setAngle(steer_p);
                /* 后轮同速直行：传 pos=0.0f 让 DriveControl 走"不转弯"分支
                 *（两轮 NORMAL_MAX_DRIVE_PCT 同速），转向完全交给舵机。 */
                DriveControl_tick(true, 0.0f, motor1Delta, motor2Delta);
            }
            s_last_pd_pos = pos;   /* D 项状态：每 tick 更新（两区都用） */
        }

        /* 同步遥测变量：DriveControl 实际下发的当前占空比（爬坡后） */
        g_telem_left  = gLeftCurrentPct;
        g_telem_right = gRightCurrentPct;

        /*=== 舵机平滑步进 ===*/
        Steering_tick();

        /*=== OLED + 遥测 (每 200ms) ===*/
        tick++;
        if (tick >= OLED_TELEM_TICKS) {
            tick = 0;
            uart_pid_send_telemetry();

            /* OLED 第0行: 状态 + 左右轮速% + 位置
             *   状态字符: T=循迹中 K=丢线容忍(Keep) L=冲出停车(Lost)
             *   例: "T L:+040 R:+000 P:+0120" */
            if (s_lost_state == 1)      g_ob[0] = 'K';
            else if (s_lost_state == 2) g_ob[0] = 'L';
            else                        g_ob[0] = 'T';
            g_ob[1] = ' ';
            g_ob[2]='L'; g_ob[3]=':'; fmt_i16(g_ob + 4,  g_telem_left);   g_ob[9]=' ';
            g_ob[10]='R'; g_ob[11]=':'; fmt_i16(g_ob + 12, g_telem_right); g_ob[17]=' ';
            g_ob[18]='P'; g_ob[19]=':'; fmt_i16(g_ob + 20, g_telem_pos);   g_ob[25]=0;
            oled_show_string(0, 0, g_ob);

            /* OLED 第2行: 12 路灰度实时黑白条 + 黑线探头数
             *   S:[...##....] b:04   (#=黑，探头0(左)~11(右))
             *   b=当前变黑探头数，扫到 A 点横线时会飙到 6+（验证横线检测） */
            g_ob[0]='S'; g_ob[1]=':'; g_ob[2]='[';
            for (uint8_t i = 0; i < 12; i++) {
                g_ob[3 + i] = sensor_get_raw(i) ? '#' : '.';
            }
            g_ob[15]=']'; g_ob[16]=' '; g_ob[17]='b'; g_ob[18]=':';
            uint8_t bc = black_count;
            g_ob[19] = '0' + (bc / 10) % 10;
            g_ob[20] = '0' + bc % 10;
            g_ob[21]=' '; g_ob[22]='Z'; g_ob[23]=':';
            /* Z: 显示当前控制分区 D=差速区(小偏移) S=舵机区(大偏移) */
            {
                float ap = gLastPositionIndex;
                if (ap < 0.0f) ap = -ap;
                g_ob[24] = (ap <= ZONE_THRESHOLD) ? 'D' : 'S';
            }
            g_ob[25]=0;
            oled_show_string(2, 0, g_ob);

            /* OLED 第4行: 电池电压 (mV，每 0.5s 更新一次，这里读最近值)
             *   BAT:xxxxx mV
             *   锂电池满电约 8400mV，欠压约 6600mV，低于此值电机出力明显下降 */
            g_ob[0]='B'; g_ob[1]='A'; g_ob[2]='T'; g_ob[3]=':'; fmt_i32(g_ob + 4, (int32_t)gVmMilliVolts);
            g_ob[10]=' '; g_ob[11]='m'; g_ob[12]='V';
            for (uint8_t i = 13; i < 16; i++) g_ob[i] = ' ';
            g_ob[16]=0;
            oled_show_string(4, 0, g_ob);

            /* OLED 第6行: 当前位置 pos（×100，-350~+350）
             *   POS: +0120  （正=线在右/负=线在左，0=正中）
             *   调试循迹用：观察 pos 变化判断分区切换和修正力度 */
            {
                int16_t pv = (int16_t)(gLastPositionIndex * 100.0f);
                uint8_t n = 0;
                g_ob[n++]='P'; g_ob[n++]='O'; g_ob[n++]='S'; g_ob[n++]=':'; g_ob[n++]=' ';
                if (pv < 0) { g_ob[n++]='-'; pv = -pv; } else { g_ob[n++]='+'; }
                g_ob[n++] = '0' + (pv/100)%10;
                g_ob[n++] = '0' + (pv/10)%10;
                g_ob[n++] = '0' + pv%10;
                while (n < 16) g_ob[n++] = ' ';
                g_ob[n]=0;
                oled_show_string(6, 0, g_ob);
            }
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
    }
}

#endif /* ICM_TEST_MODE */
