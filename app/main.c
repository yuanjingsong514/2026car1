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
#include "button.h"
#include "vm_sense.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"
#include "icm45686.h"
#include "kalman.h"
#include "line_track.h"
#include <math.h>

/*===========================================================================
 * SysTick 硬件毫秒时基 — 精确墙钟, 与主循环耗时解耦
 *   Cortex-M0+ 内核自带, 不占外设定时器。1ms 一次中断累加 g_systick_ms。
 *   行驶计时用 millis()-run_start_ms 算真实墙钟, 不受主循环每圈
 *   耗时(传感器UART/OLED I2C/PD等, 均>5ms)影响 —— 修"OLED时间比现实慢"。
 *===========================================================================*/
static volatile uint32_t g_systick_ms = 0;

void SysTick_Handler(void)
{
    g_systick_ms++;
}

/* 32位读在 M0+ 上是原子的, 直接返回即可 */
static uint32_t millis(void)
{
    return g_systick_ms;
}

/*===========================================================================
 * 配置
 *===========================================================================*/
#define ICM_TEST_MODE           0       /* 1=ICM独立测试, 0=正常循迹模式   */
#define OLED_TEST_MODE          0       /* 1=OLED纯点灯诊断, 0=正常循迹    */
#define POWERON_DELAY_MS        2000    /* 上电等待时间 (ms)              */

/* 主循环周期：5ms (200Hz) */
#define CONTROL_LOOP_DELAY_CYCLES (CPUCLK_FREQ / 200)

/* 停车: 12级线性降速到0(240ms)。
 * 收尾按速度档区分:
 *   S2 快速档(惯性大) → 反转轻刹卸残余惯性(Motor_brake)
 *   BTN1 慢速档(惯性小) → 直接断电靠减速箱自锁(Motor_stop, 无反转冲击不晃) */
#define SOFT_STOP_STEPS         12      /* 降速级数 (每级降 ~g_run_speed/12) */
#define SOFT_STOP_STEP_MS       20u     /* 每级20ms, 总降速 12×20 = 240ms */
#define BRAKE_PCT               12      /* S2快档收尾反转制动12%(轻, 减抖) */
#define BRAKE_MS                30      /* 制动30ms */

/* 起步软启动: 从启动起始速(越过电机死区)爬到LINE_BASE_SPEED。
 * ★不从0开始: 电机低占空比(<死区)转不动, 车静止积攒后突然窜动(小球前冲)。
 *   RAMP_START_PCT=可靠启动的最低速度, 第一级直接给到它, 避免长时间静止。
 * RAMP_STEPS=爬坡级数(从RAMP_START_PCT到BASE), 每级RAMP_STEP_MS ms。 */
#define RAMP_START_PCT          30      /* 启动起始速30%(越过电机死区, 避免静止后窜动) */
#define RAMP_STEPS              6       /* 6级爬坡 (30%→54%, 每级+4%) */
#define RAMP_STEP_MS            30u     /* 每级30ms, 总爬坡 6×30 = 180ms */

/*=== 速度档: 两键两档, 按下启动并保持该速度跑完1圈 ===
 *   S2  按下 → 快速模式 (SPEED_FAST%),  BTN1 按下 → 慢速模式 (SPEED_SLOW%)
 *   启动时把选中速度代入爬坡终点 + 循迹基速。 */
#define SPEED_FAST              52      /* S2 快速模式 52% */
#define SPEED_SLOW              40      /* BTN1 慢速模式 40% */

/* S2 短按启动: 按一下 → 启动跑1圈 (消抖由 StartSwitch_consumeToggleEvent 处理) */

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

/*=== 编码器圈数换算(实车标定)===
 * ENCODER_PULSES_PER_REV: 跑道1圈对应的编码器脉冲数(左右平均)。实车精调。 */
#define ENCODER_PULSES_PER_REV   20600

/*=== 圈数停车(编码器)===
 * 跑够 FINISH_LAPS 圈 → 永久停车。圈数 = 左右平均脉冲/ENCODER_PULSES_PER_REV。
 * 起跑时 gMotor*TotalPulses 清零, 故从起跑算。 */
#define FINISH_LAPS             1u      /* 短按S2启动后跑1圈自动停 */

/* ★临时标定开关: 1=OLED显示原始脉冲数(÷1000千), 0=显示圈数。
 *   标定PPR时设1, 读完数据改回0。当前已标定完(PPR=24000), 保持0。 */
#define LAP_DEBUG_PULSE         0

/*===========================================================================
 * 12路灰度传感器 — 中间/外侧分区边界
 *
 * 中间2路（探头 index 5~6）对应的 position_index 范围是 -0.5~+0.5；
 * 超出这个范围就是外侧10路，舵机介入修正。
 * 这个值应与 sensor.c 的权重表对齐（12探头，weight_i=i-5.5，加权平均）。
 *===========================================================================*/

/*===========================================================================
 * 舵机脉宽标定策略（线性比例控制, 全12路）
 *  - 舵机目标脉宽 = 1500 + positionIndex × STEER_KP (连续线性映射, 无分段)
 *  - 死区(|positionIndex|≤STEER_SERVO_DEADZONE): 回中1500(吞5/6边界噪声防抖)
 *  - 满舵封顶: 脉宽限制在 [SERVO_PULSE_LEFT_US, SERVO_PULSE_RIGHT_US]
 *  - 后轮全程两轮同速 LINE_BASE_SPEED, 转向 100% 靠舵机线性纠偏
 *  STEER_KP=42: 每1.0偏差=42μs≈15°, 弯道力度足
 *===========================================================================*/
#define STEER_KP                42.0f   /* 线性P系数: 舵机脉宽 = 1500 + pos×STEER_KP */
#define STEER_SERVO_DEADZONE    0.3f   /* 舵机死区:|pos|≤0.3 回中1500(防5/6边界抖动) */
#define SERVO_PULSE_LEFT_US     1000u   /* 左满舵μs */
#define SERVO_PULSE_RIGHT_US    1800u   /* 右满舵μs */

/* 丢线追舵：右转(顺时针,脉宽>1500)丢线时舵机打满到1710,把线找回来。轮速保持。 */
#define STEER_CENTER_US        1500u
#define LOSS_RIGHT_FULL_US     1800u   /* 右转丢线 → 舵机右满舵1800(顺时针救线, 同满舵) */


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
 * 辅助: 按线位置(positionIndex, 带符号)线性映射舵机脉宽
 *   脉宽 = 1500 + positionIndex × STEER_KP, 满舵封顶到 [1000, 1750]
 *   |positionIndex|≤STEER_SERVO_DEADZONE → 回中1500(吞5/6边界噪声)
 *   线性映射无分段, 直道偏差小→舵量小, 自然丝滑。
 *===========================================================================*/
static uint16_t pulseFromPositionIndex(float positionIndex)
{
    /* 死区内回中 */
    float absPos = (positionIndex < 0.0f) ? -positionIndex : positionIndex;
    if (absPos <= STEER_SERVO_DEADZONE) {
        return 1500u;
    }

    float pulse;
    if (positionIndex > 0.0f) {
        /* 右舵(顺时针): 查表非线性, 初段柔/末段猛, 急弯打到满舵治右转不够。
         * 锚点 {探头/index, 脉宽μs}: S6/0.5=1520, S7/1.0=1540, S8/1.5=1600, S9/2.0=1660, S10/2.5=1720, S11/3.0=1800
         * 死区0.3~S6(0.5)间线性 1500→1520 过渡 */
        static const float r_pos[6] = { 0.5f, 1.0f, 1.5f, 2.0f, 2.5f, 3.0f };
        static const uint16_t r_us[6] = { 1520u, 1540u, 1600u, 1660u, 1720u, 1800u };
        if (absPos >= r_pos[5]) {
            pulse = (float)r_us[5];
        } else {
            for (uint8_t i = 1; i < 6; i++) {
                if (absPos <= r_pos[i]) {
                    float frac = (absPos - r_pos[i-1]) / (r_pos[i] - r_pos[i-1]);
                    pulse = (float)r_us[i-1] + frac * (float)(r_us[i] - r_us[i-1]);
                    break;
                }
            }
            /* 死区~首个锚点(S6/0.5)之间插值: 1500 → 1520 */
            if (absPos < r_pos[0]) {
                float frac = (absPos - STEER_SERVO_DEADZONE) / (r_pos[0] - STEER_SERVO_DEADZONE);
                pulse = 1500.0f + frac * (float)(r_us[0] - 1500u);
            }
        }
    } else {
        /* 左舵(逆时针): 查表非线性, 与右舵对称结构, 允许逐探头精调。
         * 锚点 {|pos|/探头, 脉宽μs}: S5/0.5=1479, S4/1.0=1458, S3/1.5=1437, S2/2.0=1416, S1/2.5=1395, S0/3.0=1374
         * 死区0.3~S5(0.5)间线性 1500→1479 过渡 */
        static const float l_pos[6] = { 0.5f, 1.0f, 1.5f, 2.0f, 2.5f, 3.0f };
        static const uint16_t l_us[6] = { 1479u, 1458u, 1437u, 1416u, 1395u, 1374u };
        if (absPos >= l_pos[5]) {
            pulse = (float)l_us[5];
        } else {
            for (uint8_t i = 1; i < 6; i++) {
                if (absPos <= l_pos[i]) {
                    float frac = (absPos - l_pos[i-1]) / (l_pos[i] - l_pos[i-1]);
                    pulse = (float)l_us[i-1] + frac * (float)(l_us[i] - l_us[i-1]);
                    break;
                }
            }
            /* 死区~首个锚点(S5/0.5)之间插值: 1500 → 1479 */
            if (absPos < l_pos[0]) {
                float frac = (absPos - STEER_SERVO_DEADZONE) / (l_pos[0] - STEER_SERVO_DEADZONE);
                pulse = 1500.0f - frac * (float)(1500u - l_us[0]);
            }
        }
    }

    /* 满舵封顶(机械极限) */
    if (pulse > (float)SERVO_PULSE_RIGHT_US)  pulse = (float)SERVO_PULSE_RIGHT_US;
    if (pulse < (float)SERVO_PULSE_LEFT_US)   pulse = (float)SERVO_PULSE_LEFT_US;

    return (uint16_t)pulse;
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
 * 辅助: 把累计脉冲(左右平均)显示成圈数 "LAP:NN"
 *   圈数 = (右脉冲 + 左脉冲) / 2 / ENCODER_PULSES_PER_REV
 *   起跑时清零, 停车冻结。显示在 page 6(屏幕底部), 与时间(页3)同列居中。
 *===========================================================================*/
static void oled_show_laps(void)
{
    int32_t avg = (gMotor1TotalPulses + gMotor2TotalPulses) / 2;  /* 左右平均脉冲 */
    if (avg < 0) avg = 0;

    char t[16];
    uint8_t n = 0;

#if LAP_DEBUG_PULSE
    /* ★临时标定: 显示原始脉冲数(÷1000, 单位千), 用于实测 PPR。
     *   读完数据后把 LAP_DEBUG_PULSE 改回 0 即恢复圈数显示。
     *   PPR = 显示值×1000 ÷ 真实圈数。 */
    uint32_t pulses_k = (uint32_t)avg / 1000u;
    t[n++] = 'P'; t[n++] = ':';
    char num[10];
    uint8_t tn = 0;
    if (pulses_k == 0) num[tn++] = '0';
    uint32_t v = pulses_k;
    while (v > 0 && tn < 9) { num[tn++] = (char)('0' + (v % 10)); v /= 10; }
    while (tn > 0) t[n++] = num[--tn];
#else
    uint32_t laps = (uint32_t)avg / (uint32_t)ENCODER_PULSES_PER_REV;
    t[n++] = 'L'; t[n++] = 'A'; t[n++] = 'P'; t[n++] = ':';
    char num[8];
    uint8_t tn = 0;
    if (laps == 0) num[tn++] = '0';
    uint32_t v = laps;
    while (v > 0 && tn < 7) { num[tn++] = (char)('0' + (v % 10)); v /= 10; }
    while (tn > 0) t[n++] = num[--tn];
#endif
    t[n] = '\0';
    oled_show_string(6, 43, t);            /* page 6, 居中列 */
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

    /* SysTick 1ms 时基: 重装载 = 32MHz/1000 = 32000 → 1ms 中断, 精确墙钟。 */
    SysTick_Config(CPUCLK_FREQ / 1000u);

    oled_init();                       /* 第一时间点亮 OLED */
    oled_status(0, "BOOT");

    /*--- 电机/舵机/编码器/开关/电压 ---*/
    Motor_init();
    Steering_init();
    Encoder_init();
    StartSwitch_init();
    Button_init();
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

    uint32_t run_ms = 0;               /* 行驶累计时间 (ms), SysTick真实墙钟 */
    uint32_t run_start_ms = 0;         /* 起跑时刻的 SysTick 毫秒戳 */
    uint16_t tick = 0;
    uint16_t vmSenseTicks = 0;
    int16_t  yaw = 0;
    int16_t  gyr_filt = 0;

    /* 当前行驶速度(百分比): S2启动=SPEED_FAST, BTN1启动=SPEED_SLOW。循迹全程用它。 */
    int16_t g_run_speed = SPEED_FAST;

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
        /*=== 启动检测: S2=快速档, BTN1=慢速档。任一键按一下 → 以对应速度跑1圈 ===*/
        bool do_start = false;
        if (StartSwitch_consumeToggleEvent() && !gSystemRunning) {
            g_run_speed = SPEED_FAST;           /* S2 → 快速模式 */
            do_start = true;
        } else if (Button_consumeToggleEvent() && !gSystemRunning) {
            g_run_speed = SPEED_SLOW;           /* BTN1 → 慢速模式 */
            do_start = true;
        }
        if (do_start) {
            gSystemRunning = true;
            run_start_ms = millis();            /* 计时从0开始 */
            run_ms = 0;
            gMotor1TotalPulses = 0;             /* 圈数清零, 从起跑算 */
            gMotor2TotalPulses = 0;
            oled_clear();
            oled_show_time(run_ms);
            oled_show_laps();

            /*=== 起步软启动: 从启动起始速(越过死区)爬到 g_run_speed ===
             * 第一级直接给RAMP_START_PCT(避免低占空比静止后突然窜动), 再逐级爬到选中速度。
             * 阻塞式爬坡, 爬完才进正常循迹。爬坡期间舵机维持回中直行。 */
            Steering_holdCenter();
            for (uint8_t rs = 0; rs < RAMP_STEPS; rs++) {
                int16_t sp = (int16_t)(RAMP_START_PCT +
                    ((int32_t)(g_run_speed - RAMP_START_PCT) * rs / (RAMP_STEPS - 1)));
                Motor_setSpeed(sp, sp);
                Steering_tick();
                for (uint16_t d = 0; d < RAMP_STEP_MS; d++) {
                    delay_cycles(CPUCLK_FREQ / 1000u);
                }
            }
            /* 爬坡完成, 计时基准点设到此刻(爬坡期间不算行驶时间) */
            run_start_ms = millis();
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

        /*=== 行驶计时: SysTick 真实墙钟, 跟循环耗时无关 ===*/
        run_ms = millis() - run_start_ms;

        /*=== 读灰度传感器位置 ===
         * sensor_calc_position() 返回 int16_t position (范围约 -550~+550)
         * 转为 float positionIndex (范围约 -5.5~+5.5) */
        int16_t position = sensor_calc_position();

        /*=== 圈数停车: 左右平均脉冲折算圈数 ≥ FINISH_LAPS → 永久停车 ===
         *   圈数 = (gMotor1+gMotor2)/2 / ENCODER_PULSES_PER_REV。 */
        {
            int32_t avg_pulses = (gMotor1TotalPulses + gMotor2TotalPulses) / 2;
            if (avg_pulses < 0) avg_pulses = 0;
            uint32_t laps = (uint32_t)avg_pulses / (uint32_t)ENCODER_PULSES_PER_REV;
            if (laps >= FINISH_LAPS) {
                gSystemRunning = false;              /* 永久停(同S2停) */
                Steering_holdCenter();
                /*=== 软停车: 12级线性降速到0 (240ms) + 反转轻刹收尾 ===
                 * 逐步降速避免急停把惯性甩前(小球前滚); 降速期间舵机维持回中。 */
                for (uint8_t ss = SOFT_STOP_STEPS; ss >= 1; ss--) {
                    int16_t sp = (int16_t)((int32_t)g_run_speed * ss / SOFT_STOP_STEPS);
                    Motor_setSpeed(sp, sp);
                    Steering_tick();
                    for (uint16_t d = 0; d < SOFT_STOP_STEP_MS; d++) {
                        delay_cycles(CPUCLK_FREQ / 1000u);
                    }
                }
                /* 收尾按速度档: S2快档(惯性大)反转刹, BTN1慢档(惯性小)直接断电 */
                if (g_run_speed >= SPEED_FAST) {
                    Motor_brake(BRAKE_PCT, BRAKE_MS);   /* S2快档: 反转轻刹卸残余惯性 */
                } else {
                    Motor_stop();                       /* BTN1慢档: 断电, 减速箱自锁(无反转冲击) */
                }
                oled_show_time(run_ms);              /* 冻结最终时间 */
                oled_show_laps();                    /* 冻结最终圈数 */
                Steering_tick();
                delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
                continue;
            }
        }

        /*=== 舵机 + 后轮协同(全程线性P)===
         *   正常循迹: 舵机=1500+pos×STEER_KP 线性纠偏 + 两轮同速
         *   两侧急弯(探头1+10同时): 回中 + 两轮同速
         *   全白丢线 → 轮速冻结 + 右舵救线1710μs */
        bool left_outer  = sensor_get_raw(1);    /* 左急弯: 探头1(12路启用, 原2) */
        bool right_outer = sensor_get_raw(10);   /* 右急弯: 探头10(原9); 留0/11作极限冗余 */

        if (left_outer && right_outer) {
            /* 两侧急弯同时触发（十字/T 字/全黑）→ 当作直行，回中 + 两轮同速 */
            Steering_holdCenter();
            Motor_setSpeed(g_run_speed, g_run_speed);
            g_telem_left  = g_run_speed;
            g_telem_right = g_run_speed;
            last_left_pct  = g_run_speed;
            last_right_pct = g_run_speed;
        } else if (sensor_is_lost()) {
            /* 全白丢线 → 轮速冻结(复现上次有效输出)；舵机按丢线方向救线：
             *   右舵丢线(车头已右偏,顺时针) → 舵机打满右满舵(1780μs)把线找回来；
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
            /* === 正常循迹: 全程查表/线性P舵机 + 两轮同速 === */
            float positionIndex = sensorPositionToIndex(position);

            /* 舵机: 线性映射 1500 + pos×STEER_KP(死区内回中, 满舵封顶) */
            Steering_setPulseUs(pulseFromPositionIndex(positionIndex));

            /* 电机: 两轮始终同速 LINE_BASE_SPEED, 转向 100% 靠舵机 (无差速)。 */
            Motor_setSpeed(g_run_speed, g_run_speed);
            g_telem_left  = g_run_speed;
            g_telem_right = g_run_speed;
            last_left_pct  = g_run_speed;
            last_right_pct = g_run_speed;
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
            oled_show_laps();              /* 圈数显示(page 6) */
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
