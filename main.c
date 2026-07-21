/**
 * @file    main.c
 * @brief   循迹 + 全白陀螺航向保持 — 黑线循迹, 丢线时陀螺保持直线
 *
 *   交互:
 *     MENU  : 车不动。长按 PB16 >=1s 进 RUN (reset_yaw 锁定当前航向=0)
 *     RUN   : 黑线→循迹, 全白→陀螺航向保持。长按 PB16 >=2s 停车回 MENU
 *
 *   主循环分发 (每 5ms):
 *     black_count > 0  → line_track_run() (位置PD循迹, line_track.c)
 *     black_count == 0 → 陀螺航向保持 PD (本文件, 目标 yaw=0)
 *       err = 0 - yaw; diff = Kp·err + Kd·(err-last_err) (连续控制,无死区)
 *       diff → 限幅 → 输出低通 → 软输出死区 → 左右 PWM
 *       left = BASE_SPEED - out; right = BASE_SPEED + out
 *
 *   ★ 基础速度统一 BASE_SPEED=200 (与 line_track LINE_BASE_SPEED 一致),
 *     循迹/航向保持同速, 切换无速度跳变。
 *
 *   ★ 航向基准: 进 RUN 瞬间 mpu6050_reset_yaw() (当前朝向=0°),
 *     全白时按 0° 保持直行, 不管上电车在哪都航向明确。
 *
 *   ★ 航向 PD 方向 (实测确认正确, 勿翻):
 *     err>0 (yaw<0 车顺时针偏) -> 左慢右快 -> 逆时针回正
 *
 *   OLED:
 *     page0: ST:MENU/RUN  T:xxxxx  (目标航向)
 *     page2: Y:xxxxxx               (当前 yaw)
 *     page4: D:xxxx L:xxx R:xxx     (差速 / 左右 PWM)
 *     page6: 提示
 */

#include "system.h"
#include "motor.h"
#include "oled.h"
#include "mpu6050.h"
#include "button.h"
#include "sensor.h"
#include "line_track.h"
#include "uart_pid.h"

/*===========================================================================
 * 配置
 *===========================================================================*/
#define BTN_HOLD_START_TICKS    200     /* MENU->RUN 长按 >=1s (200x5ms)   */
#define BTN_HOLD_STOP_TICKS     400     /* RUN->MENU 长按 >=2s (400x5ms)   */

/* ★ 基础速度统一 200 (与 line_track LINE_BASE_SPEED 一致)
 *   循迹/航向保持同速, 黑线↔全白切换无速度跳变。 */
#define BASE_SPEED              200     /* 基础前进速度 (循迹+航向保持统一)  */
#define DIFF_MAX                80      /* 航向差速限幅 (对齐 line_track 量级)*/

/* ★ 全白边走边转角度环 (持续向最近 90° 档 0/±90/±180 修正, 不停车)
 *
 *   全白时每帧 target = nearest_90(yaw), 车保持前进 (WHITE_SPEED=220),
 *   用前进差速转向修正到最近标准朝向 (0 / ±90 / ±180)。
 *   "最近调整": yaw 离哪个 90° 档近就归哪个 (nearest_90 自动)。
 *   ★ 不锁目标不停车: target 随 yaw 动态更新, 车转到哪修到哪附近。 */
#define WHITE_SPEED             220     /* 全白边走边转基础速度 (与循迹LINE_BASE_SPEED一致) */

/* ★ 直线模式全白目标: 就近三选 {0, +182, -182}
 *   yaw 离 0 近→转0(不转), 离+182近→转+182, 离-182近→转-182。 */
#define LINE_TARGET_DEG         182.0f  /* 直线模式全白目标角 (±182, 加0三选) */

/* ★ 全白专用角度环参数 (浮点度, 照参考工程 TI_Car)
 *   turn = Kp·err + Kd·(-rate_dps)
 *     err      = wrap180(target - yaw)  度
 *     rate_dps = 角速度 °/s (rate_LSB / 131, ±250°/s 量程)
 *   - Kp: 度→PWM 差速 (参考 HEADING_KP=2.5, 调到 3.0 匹配你 base 150)
 *   - Kd: °/s→PWM 阻尼 (参考 HEADING_KD=0.4)
 *   - 微分用角速度反向抑制, 转向中提前减速防过冲
 *   ★ 2026-07-21 治振荡: Kp 适中 + Kd 阻尼配套调。还摆→减Kp或加Kd。 */
#define WHITE_KP                3.0f    /* 比例增益 (度→PWM)                */
#define WHITE_KD                0.4f    /* 微分增益 (°/s→PWM, 阻尼)         */
#define RATE_LSB_PER_DPS        131.0f  /* ±250°/s 量程灵敏度 (LSB/(°/s))   */
#define WHITE_DIFF_MAX          80      /* 差速限幅                          */
#define WHITE_DEADBAND_DEG      2.0f    /* 死区 (度), 死区内不修正           */
/* ★ 稳定后动态校准 (改严格, 治"没转正就清零")
 *   原 20帧(0.1s)+2°死区太宽松, 车还在转的过程中经过死区就误判稳定→reset yaw→停止修正→车身斜着出去。
 *   改严格: 连续 STABLE_TICKS 帧(1秒) err<STABLE_ERR 且 角速度<STABLE_RATE 才算真正稳定。
 *   STABLE_ERR=1° (比死区2°更严), STABLE_RATE=3°/s (车真的停转)。 */
#define WHITE_STABLE_TICKS      200     /* 连续200帧(1s)真正稳定才 reset yaw */
#define WHITE_STABLE_ERR_DEG    0.5f    /* 稳定判定 err 阈值 (比死区严, 0.5°) */
#define WHITE_STABLE_RATE_DPS   3.0f    /* 稳定判定 角速度阈值 (车真停转, 3°/s) */

/*===========================================================================
 * ★ 8字模式 (FIG8) — 全白停车原地转 ±235° (就近选) 再继续循迹
 *
 *   8字过 gap 动作: 循迹中全白 → 停车 → 原地转(左右反向)到 ±235°
 *   就近选: 当前 yaw 离 +235 近转 +235, 离 -235 近转 -235。
 *   转到位 (|err|<PIVOT_DONE_DEG) → 继续循迹 (等黑线)。
 *===========================================================================*/
#define FIG8_TARGET_DEG         235.0f  /* 8字目标角 (±235, 就近选) */
#define FIG8_PIVOT_SPEED        130     /* 原地转基础速度 (左右反向±PD) */
#define FIG8_PIVOT_KP           3.0f    /* 原地转 P 增益 (度→PWM) */
#define FIG8_PIVOT_KD           0.4f    /* 原地转 D 增益 (°/s→PWM) */
#define FIG8_PIVOT_DIFF_MAX     100     /* 原地转差速限幅 */
#define FIG8_PIVOT_DONE_DEG     2.0f    /* 原地转到位阈值 (|err|<2°算完成) */

/* Yaw PD 控制 (整数移位, 治 S 形振荡)
 *   p = (err      * YKP_NUM) >> YKP_SHIFT   →  Kp = 1/8 = 0.125
 *   d = ((err-el) * YKD_NUM) >> YKD_SHIFT   →  Kd = 3/8 = 0.375 (阻尼, 抑制过冲)
 *   err=200(2度) → p=25, 限到 DIFF_MAX=40
 *
 *   ★ 关键: 取消硬死区(原 YAW_DEADBAND), 改连续控制。
 *     硬死区会让 diff 在阈值处突跳 → 自激极限环振荡(S形)。
 *     小 err 自然产生小 diff, 连续平滑, 不跳变。
 *   ★ 2026-07-20: 死区改平滑过渡后仍有小幅频繁抖 → 判为 Kp 略超临界,
 *     Kp 0.25→0.125 减半降环增益压振荡 (单变量验证)。 */
#define YKP_NUM                 1
#define YKP_SHIFT               3       /* Kp = 0.125 (原 0.25, 减半治小幅振荡) */
#define YKD_NUM                 3
#define YKD_SHIFT               3       /* Kd = 0.375 (D 阻尼)              */

/* 输出低通 (一阶 IIR 浮点, 平滑电机指令, 防每帧突变冲击)
 *   diff_smooth += SMOOTH_ALPHA * (turn - diff_smooth)
 *   alpha = 0.3 (约 2~3 帧收敛, 既平滑又不拖沓) */
#define SMOOTH_ALPHA            0.3f

/*===========================================================================
 * 缓冲 / 工具
 *===========================================================================*/
static char g_ob[22];

/*===========================================================================
 * UART 中断: 传感器数据接收 (PB7=RX) + 错误恢复
 *
 * ★ 关键: 必须处理所有已使能/可能触发的中断源, 否则未清除的中断标志
 *        会导致中断风暴 → 系统锁死。
 *===========================================================================*/
void UART1_IRQHandler(void)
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

/* PD 闭环状态 (跨帧保持, 进 RUN 时清零) */
static int32_t s_last_err    = 0;       /* 上一帧 err (已不用, 留兼容)       */
static float   s_diff_smooth_f = 0.0f;  /* 输出低通后的 turn (float)         */
static uint8_t s_was_lost    = 1;       /* 上一帧是否全白(1=全白/初值), 切换防冲击 */
static uint16_t s_stable_ticks = 0;     /* err 连续在死区内的帧数 (稳定校准用) */

/* ★ 模式系统 (MENU 短按切换): 直线循迹 vs 8字 */
typedef enum { MODE_LINE = 0, MODE_FIG8 = 1 } run_mode_t;
static run_mode_t s_run_mode = MODE_LINE;   /* 当前运行模式 (MENU 选中) */

/* ★ 8字模式子状态 (全白→原地转±235→继续) */
typedef enum { F8_DRIVE = 0, F8_PIVOT = 1 } fig8_state_t;
static fig8_state_t s_fig8_state = F8_DRIVE;  /* 8字当前子状态 */
static float   s_fig8_target  = 0.0f;         /* 8字原地转目标 (±235 就近选) */
static uint8_t s_fig8_pivot_active = 0;       /* 当前是否在原地转 (0=否) */

/* (全白边走边转版: 无状态机, 每帧直接 nearest_90(yaw) 当目标, 不需 stage/frames/target) */

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/*===========================================================================
 * nearest_90 — 把 yaw 归到最近的 90° 整数倍档 (0 / ±90 / ±180 / ±270 ...)
 *
 *   标准档: 90° 的整数倍 (0, 90, -90, 180, -180, 270, -270 ...)。
 *   "最近调整": 当前 yaw 离哪个档近就归到哪个档。
 *     例: 50°→90°(+40), 100°→90°(-10), 140°→180°(+40),
 *         170°→180°(+10), 10°→0°(不转), -50°→-90°(-40)
 *
 *   实现: STEP=9000 centidegree (90°), HALF=4500 (四舍五入阈值)。
 *   C 整数除法向零截断, 正负分别处理。
 *
 *   ★ 不做模 360 归一化: yaw 是连续累加值, 多圈也能命中档位。
 *   ★ 全白时每帧用此算修正目标, 车边走边转向最近 90° 档。
 *===========================================================================*/
/* nearest_90 — 归到最近的 90° 整数倍档 (0/±90/±180/±270...) (浮点度)
 *   照参考工程 nearestCardinalDeg: yaw/90 四舍五入 × 90。
 *   例: 50°→90, 100°→90, 140°→180, -50°→-90 */
static float nearest_90(float yaw_deg)
{
    float ratio = yaw_deg / 90.0f;
    int32_t steps = (int32_t)((ratio >= 0.0f) ? (ratio + 0.5f) : (ratio - 0.5f));
    return (float)steps * 90.0f;
}

/* wrap180 — 角度差包装到 [-180, +180) 度, 取最短转向方向
 *   治跨 ±180° 边界乱转。例: err=350°→-10°, err=200°→-160° */
static float wrap180(float deg)
{
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

/* nearest_235 — 就近选 ±235° (固定两个值, 不做模360归一化)
 *   当前 yaw 离 +235 近返回 +235, 离 -235 近返回 -235。
 *   例: yaw=100 → 离+235(差135) 离-235(差335) → 返回+235
 *       yaw=-100 → 离-235(差135) 离+235(差335) → 返回-235
 *       yaw=300 → 离+235(差65) → 返回+235
 *   ★ 用绝对差判断, 不归一化角度 (用户要固定±235两个值)。 */
static float nearest_235(float yaw_deg)
{
    float d_pos = (yaw_deg >= FIG8_TARGET_DEG) ? (yaw_deg - FIG8_TARGET_DEG) : (FIG8_TARGET_DEG - yaw_deg);
    float d_neg = (yaw_deg >= -FIG8_TARGET_DEG) ? (yaw_deg + FIG8_TARGET_DEG) : (-FIG8_TARGET_DEG - yaw_deg);
    return (d_pos <= d_neg) ? FIG8_TARGET_DEG : -FIG8_TARGET_DEG;
}

/* nearest_line_target — 直线模式全白目标: 就近三选 {0, +182, -182}
 *   yaw 离 0 最近→返回0, 离+182最近→返回+182, 离-182最近→返回-182。
 *   例: yaw=10→0(不转), yaw=100→+182, yaw=-100→-182, yaw=300→0(差60) */
static float nearest_181(float yaw_deg)
{
    /* 三个候选: 0, +LINE_TARGET_DEG, -LINE_TARGET_DEG, 取绝对差最小者 */
    float d_zero = (yaw_deg >= 0.0f) ? yaw_deg : -yaw_deg;
    float d_pos  = (yaw_deg >= LINE_TARGET_DEG) ? (yaw_deg - LINE_TARGET_DEG) : (LINE_TARGET_DEG - yaw_deg);
    float d_neg  = (yaw_deg >= -LINE_TARGET_DEG) ? (yaw_deg + LINE_TARGET_DEG) : (-LINE_TARGET_DEG - yaw_deg);

    if (d_pos <= d_neg && d_pos <= d_zero) return LINE_TARGET_DEG;
    if (d_neg <= d_pos && d_neg <= d_zero) return -LINE_TARGET_DEG;
    return 0.0f;
}

/* fmt_float_deg — 浮点度 → buf (左对齐, 1位小数), 返回字节数
 *   例: 90.0→"90.0", -45.5→"-45.5", 0.0→"0.0"
 *   用于 OLED 显示 yaw/TG (度, float) */
static uint8_t fmt_float_deg(char *buf, float deg)
{
    uint8_t i = 0;
    if (deg < 0.0f) { buf[i++] = '-'; deg = -deg; }
    /* 整数部分 (0~360) */
    int32_t ipart = (int32_t)deg;
    char tmp[4]; uint8_t t = 0;
    if (ipart == 0) tmp[t++] = '0';
    while (ipart > 0) { tmp[t++] = '0' + (ipart % 10); ipart /= 10; }
    while (t > 0) buf[i++] = tmp[--t];
    /* 小数部分 1 位 */
    int32_t frac = (int32_t)((deg - (float)(int32_t)deg) * 10.0f + 0.5f);
    if (frac > 9) frac = 9;
    buf[i++] = '.';
    buf[i++] = '0' + frac;
    return i;
}

static uint8_t fmt_i16(char *buf, int16_t val)
{
    uint8_t i = 0;
    int16_t v = val;
    if (v < 0) { buf[i++] = '-'; v = (int16_t)(-v); }
    else       { buf[i++] = ' '; }
    if (v >= 1000) buf[i++] = (char)('0' + (v / 1000) % 10);
    else           buf[i++] = ' ';
    if (v >= 100)  buf[i++] = (char)('0' + (v / 100)  % 10);
    else           buf[i++] = ' ';
    if (v >= 10)   buf[i++] = (char)('0' + (v / 10)   % 10);
    else           buf[i++] = ' ';
    buf[i++] = (char)('0' + (v % 10));
    return i;
}

static uint8_t fmt_i32(char *buf, int32_t val)
{
    uint8_t i = 0;
    int32_t v = val;
    if (v < 0) { buf[i++] = '-'; v = -v; }
    else       { buf[i++] = ' '; }
    if (v >= 100000) buf[i++] = (char)('0' + (v / 100000) % 10);
    else             buf[i++] = ' ';
    if (v >= 10000)  buf[i++] = (char)('0' + (v / 10000)  % 10);
    else             buf[i++] = ' ';
    if (v >= 1000)   buf[i++] = (char)('0' + (v / 1000)   % 10);
    else             buf[i++] = ' ';
    if (v >= 100)    buf[i++] = (char)('0' + (v / 100)    % 10);
    else             buf[i++] = ' ';
    if (v >= 10)     buf[i++] = (char)('0' + (v / 10)     % 10);
    else             buf[i++] = ' ';
    buf[i++] = (char)('0' + (v % 10));
    return i;
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();
    motor_start();
    sensor_init();

    /* 使能 UART RX 中断 (传感器数据接收, PB7=RX)
     * ★ 只使能 RX, 其它中断源 (TX/RT/错误) 在 ISR 中兜底清除 */
    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    oled_init();
    line_track_init();
    button_init();

    oled_show_string(0, 0, " TRACK + YAW     ");
    oled_show_string(2, 0, " KEEP STILL...   ");
    oled_show_string(4, 0, " CALIBRATING     ");
    oled_show_string(6, 0, "                 ");

    mpu6050_init();              /* 阻塞校准 ~1s, 须静止 */
    mpu6050_reset_yaw();         /* 清零起步 */

    /* MENU 首屏 */
    oled_show_string(0, 0, " MENU HOLD=GO    ");
    oled_show_string(2, 0, " Y:              ");
    oled_show_string(4, 0, " HOLD 1s TO RUN  ");
    oled_show_string(6, 0, " MPU OK          ");

    uint8_t  phase      = 0;     /* 0=MENU, 1=RUN                    */
    uint16_t hold_ticks = 0;
    uint16_t disp_tick  = 0;

    /* 闭环遥测 (OLED 显示用) */
    float    cur_yaw  = 0.0f;   /* 度 (float) */
    int32_t  cur_diff = 0;
    int16_t  cur_left = 0;
    int16_t  cur_right= 0;

    while (1) {
        delay_cycles(CPUCLK_FREQ / 200);   /* 5ms 节拍 */

        /* ★ yaw 积分始终更新 (MENU/RUN 都更, 方便 MENU 态看 yaw) */
        mpu6050_yaw_update();

        bool down = button_is_down();
        bool pressed = button_check_press();   /* 短按单次触发 (MENU 切模式用) */

        if (phase == 0) {
            /*=== MENU: 车不动 ===*/
            motor_set_both(0, 0);

            /* 短按切换模式: 直线 ↔ 8字 */
            if (pressed) {
                s_run_mode = (s_run_mode == MODE_LINE) ? MODE_FIG8 : MODE_LINE;
                hold_ticks = 0;   /* 切模式时清长按计时 */
            }
            if (down) {
                if (++hold_ticks >= BTN_HOLD_START_TICKS) {
                    /* 进 RUN: 锁定当前航向 (yaw 清零作目标)
                     *   同时清 PD 状态, 防上次残留/首帧 D 冲击 */
                    mpu6050_reset_yaw();
                    s_last_err    = 0;
                    s_diff_smooth_f = 0.0f;
                    s_was_lost    = 1;     /* 假设起步可能全白, 让首次全白分支正常进 */
                    s_fig8_state  = F8_DRIVE;   /* 8字从循迹起步 */
                    s_fig8_pivot_active = 0;
                    cur_yaw   = 0.0f;
                    cur_diff  = 0;
                    cur_left  = 0;
                    cur_right = 0;
                    phase      = 1;
                    hold_ticks = 0;
                    disp_tick  = 0;
                }
            } else {
                hold_ticks = 0;
            }
        } else {
            /*=== RUN: 黑线循迹 / 全白陀螺航向保持 分发 ===*/
            uint8_t bc = sensor_get_black_count();

            if (bc > 0) {
                /*--- 黑线: 循迹主导 (line_track_run 内部写电机) ---*/
                /* ★ 从全白刚进黑线 (s_was_lost==1): 按模式处理 */
                if (s_was_lost == 1) {
                    if (s_run_mode == MODE_LINE) {
                        /* 直线模式: 清零 yaw 重建航向基准 */
                        mpu6050_reset_yaw();
                        s_stable_ticks = 0;
                    } else {
                        /* 8字模式: 退出原地转, 回到循迹 (不清零 yaw, 保留 235° 累积) */
                        s_fig8_state = F8_DRIVE;
                        s_fig8_pivot_active = 0;
                    }
                }
                line_track_run();
                cur_left  = g_telem_left;
                cur_right = g_telem_right;
                cur_diff  = 0;          /* 循迹态不显示航向 diff */
                cur_yaw   = mpu6050_get_yaw();

                /* 循迹态: 不需要 s_last_err (微分已改用角速度), 只标记非全白 */
                s_was_lost = 0;
            } else {
                /*--- 全白: 按模式分发 ---*/
                if (s_run_mode == MODE_FIG8) {
                    /*=== 8字模式: 全白停车 → 原地转 ±235° → 继续 ===*/
                    if (s_was_lost == 0) {
                        /* 刚进全白: 停车, 锁定就近 ±235° 目标, 进原地转 */
                        s_fig8_target = nearest_235(mpu6050_get_yaw());
                        s_fig8_state  = F8_PIVOT;
                        s_fig8_pivot_active = 1;
                        s_diff_smooth_f = 0.0f;
                        s_was_lost = 1;
                    }

                    if (s_fig8_state == F8_PIVOT) {
                        /* 原地转到 s_fig8_target (左右反向 PD) */
                        cur_yaw = mpu6050_get_yaw();
                        float err = wrap180(s_fig8_target - cur_yaw);
                        float rate_dps = (float)mpu6050_get_rate() / RATE_LSB_PER_DPS;
                        float turn = FIG8_PIVOT_KP * err - FIG8_PIVOT_KD * rate_dps;
                        if (turn >  FIG8_PIVOT_DIFF_MAX) turn =  FIG8_PIVOT_DIFF_MAX;
                        if (turn < -FIG8_PIVOT_DIFF_MAX) turn = -FIG8_PIVOT_DIFF_MAX;
                        s_diff_smooth_f += SMOOTH_ALPHA * (turn - s_diff_smooth_f);
                        float out = s_diff_smooth_f;

                        /* 到位判定: |err|<阈值 → 停车, 等黑线继续循迹 */
                        if (err <= FIG8_PIVOT_DONE_DEG && err >= -FIG8_PIVOT_DONE_DEG) {
                            motor_set_both(0, 0);
                            cur_left = 0; cur_right = 0; cur_diff = 0;
                            /* 不清 yaw, 不退出 PIVOT — 保持停车直到黑线出现 */
                        } else {
                            /* 原地转: 左右反向 left=+out right=-out (车不动原地转) */
                            cur_left  = (int16_t)( FIG8_PIVOT_SPEED + out);
                            cur_right = (int16_t)(-FIG8_PIVOT_SPEED + out);
                            cur_diff  = (int16_t)out;
                            motor_set_both(cur_left, cur_right);
                        }
                    } else {
                        /* F8_DRIVE 但当前全白 (不该发生, 兜底停车) */
                        motor_set_both(0, 0);
                        cur_left = 0; cur_right = 0; cur_diff = 0;
                    }
                } else {
                    /*=== 直线模式: 边走边转, 持续向最近 90° 档 (0/±90/±180) 修正 ===*/
                    if (s_was_lost == 0) {
                        s_last_err       = 0;
                        s_diff_smooth_f  = 0.0f;
                        s_was_lost       = 1;
                    }

                    cur_yaw = mpu6050_get_yaw();
                    float target = nearest_181(cur_yaw);   /* 直线模式: 就近 ±181° */
                    float err = wrap180(target - cur_yaw);
                    float rate_dps = (float)mpu6050_get_rate() / RATE_LSB_PER_DPS;
                    float turn = WHITE_KP * err - WHITE_KD * rate_dps;
                    if (turn >  WHITE_DIFF_MAX) turn =  WHITE_DIFF_MAX;
                    if (turn < -WHITE_DIFF_MAX) turn = -WHITE_DIFF_MAX;

                    /* 稳定后动态校准 (err<0.5° 且 角速度<3°/s 持续1秒才 reset) */
                    if (err <= WHITE_STABLE_ERR_DEG && err >= -WHITE_STABLE_ERR_DEG
                        && rate_dps < WHITE_STABLE_RATE_DPS && rate_dps > -WHITE_STABLE_RATE_DPS) {
                        if (++s_stable_ticks >= WHITE_STABLE_TICKS) {
                            mpu6050_reset_yaw();
                            s_stable_ticks = 0;
                        }
                    } else {
                        s_stable_ticks = 0;
                    }

                    s_diff_smooth_f += SMOOTH_ALPHA * (turn - s_diff_smooth_f);
                    float out = s_diff_smooth_f;

                    cur_left  = (int16_t)(WHITE_SPEED - out);
                    cur_right = (int16_t)(WHITE_SPEED + out);
                    cur_diff  = (int16_t)out;
                    motor_set_both(cur_left, cur_right);
                }
            }

            /* 长按 >=2s 停车回 MENU */
            if (down) {
                if (++hold_ticks >= BTN_HOLD_STOP_TICKS) {
                    motor_set_both(0, 0);
                    phase      = 0;
                    hold_ticks = 0;
                    oled_show_string(0, 0, " MENU HOLD=GO    ");
                    oled_show_string(4, 0, " HOLD 1s TO RUN  ");
                    oled_show_string(6, 0, " STOPPED         ");
                }
            } else {
                hold_ticks = 0;
            }
        }

        /*=== OLED: 每 200ms ===*/
        if (++disp_tick >= 40) {
            disp_tick = 0;

            /* page0: 模式 + 状态 */
            if (phase == 0) {
                /* MENU: 显示当前选中模式 */
                if (s_run_mode == MODE_FIG8) {
                    oled_show_string(0, 0, " MENU FIG8 HOLD= ");
                } else {
                    oled_show_string(0, 0, " MENU LINE HOLD= ");
                }
            } else if (s_run_mode == MODE_FIG8 && s_fig8_pivot_active) {
                oled_show_string(0, 0, " F8   PIVOT 235  ");  /* 8字原地转 */
            } else if (!s_was_lost) {
                oled_show_string(0, 0, " RUN  TRK(line)  ");
            } else {
                oled_show_string(0, 0, " RUN  YAW->90    ");  /* 直线全白 */
            }

            /* page2: 当前 yaw (度, float, 左对齐) */
            {
                static char ybuf[18];
                uint8_t n = 0;
                ybuf[n++]='Y'; ybuf[n++]=':';
                n += fmt_float_deg(ybuf + n, mpu6050_get_yaw());
                while (n < 16) ybuf[n++] = ' ';
                ybuf[16] = 0;
                oled_show_string(2, 0, ybuf);
            }

            /* page4: 差速 + 左右 PWM (RUN 态有意义) */
            g_ob[0]='D'; g_ob[1]=':';
            (void)fmt_i16(g_ob + 2, (int16_t)cur_diff);
            g_ob[7]=' ';
            g_ob[8]='L'; g_ob[9]=':';
            (void)fmt_i16(g_ob + 10, cur_left);
            g_ob[15]=' '; g_ob[16]=0;
            oled_show_string(4, 0, g_ob);

            /* page6: TG = 当前模式全白目标 (度, float, 左对齐)
             *   直线模式: nearest_181 (±181 就近)
             *   8字模式: nearest_235 (±235 就近) */
            {
                static char tbuf[18];
                uint8_t n = 0;
                float tg = (s_run_mode == MODE_FIG8)
                         ? nearest_235(mpu6050_get_yaw())
                         : nearest_181(mpu6050_get_yaw());
                tbuf[n++]='T'; tbuf[n++]='G'; tbuf[n++]=':';
                n += fmt_float_deg(tbuf + n, tg);
                while (n < 16) tbuf[n++] = ' ';
                tbuf[16] = 0;
                oled_show_string(6, 0, tbuf);
            }
        }
    }
}