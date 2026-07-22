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
 * ★ 8字模式 (FIG8) — 两半圆弧 + 两对角 gap, gap 走对角线交叉
 *
 *   赛道布局 (yaw=0 基准 = 发车时车头朝B = 朝右):
 *       A(左上) ── gap ── B(右上)
 *         ╲ 左弧AD   右弧BC ╱
 *       D(左下) ── gap ── C(右下)
 *     路径: A→C→B→D→A 循环 (沿弧循迹 + gap 走对角线)
 *
 *   ★★ yaw 符号 (实测确认 2026-07-21): 本机 yaw 为【逆时针为正, 顺时针为负】
 *     (手动摆车头: 顺时针转 Y 从0变负, 逆时针转 Y 变正)。
 *     朝D(下偏左)= -44°, 沿右弧C→B逆时针绕半圈 = +182°。
 *
 *   ★ gap 目标 = 两个对角线的【绝对方向角】(基于 yaw=0 朝右, 逆时针+):
 *     gap 偶数次 (A→C): 朝右下, 顺时针转 ≈ -39°
 *     gap 奇数次 (B→D): 朝左下, 实测标定 ≈ +210° (到B时yaw≈+182, 再转到+210)
 *
 *   ★ yaw 连续累加 (转2圈到720) 用 wrap180(target-yaw) 取最短转向,
 *     target 是固定绝对角不受 yaw 累加影响 → 永远正确。
 *
 *   gap 动作: 循迹中全白 → 原地转到本轮绝对目标角 → 沿该方向直行 → 见黑线
 *===========================================================================*/
#define FIG8_GAP_TARGET_A_DEG   (-40.0f) /* 挡1: 朝右下 (顺时针-) */
#define FIG8_GAP_TARGET_B_DEG   ( 40.0f) /* 挡2: 朝右下另一侧 (逆时针+) */
#define FIG8_GAP_TARGET_C_DEG   ( 254.0f)/* 挡3: 朝左下 (逆时针+ 大角度) */
#define FIG8_GAP_TARGET_D_DEG   (-254.0f)/*挡4: 朝左下另一侧 (顺时针- 大角度) */
#define FIG8_GAP_DRIVE_SPEED    240     /* gap 转到位后沿目标方向直行速度       */
#define FIG8_PIVOT_SPEED        130     /* 原地转基础速度 (左右反向±PD) */
#define FIG8_PIVOT_KP           3.0f    /* 原地转 P 增益 (度→PWM) */
#define FIG8_PIVOT_KD           0.4f    /* 原地转 D 增益 (°/s→PWM) */
#define FIG8_PIVOT_DIFF_MAX     100     /* 原地转差速限幅 */
#define FIG8_PIVOT_DONE_DEG     2.0f    /* 原地转角度到位阈值 (|err|<2°) */
#define FIG8_PIVOT_DONE_RATE    10.0f   /* 原地转角速度到位阈值 (|rate|<10°/s, 车真停转才算摆正) */
/* ★ 原地转每轮最低驱动 (治电机死区导致"不动"):
 *   PIVOT 态 left=+SPEED+out / right=-SPEED+out, 当 err 大 (turn 打满限幅) 时
 *   其中一轮会被压到接近 0 → 落入 MOTOR_DEADBAND(50) → 滑行停车 → 车原地不转。
 *   设最小驱动量, 保证正反转的两轮都越过死区, 真正原地自转。
 *   PIVOT_MIN = MOTOR_DEADBAND + 余量, 取 80 (>50 越过死区, 且不致过快)。 */
#define FIG8_PIVOT_MIN          80      /* 原地转每轮最低有效驱动 (>MOTOR_DEADBAND) */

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

/* ★ 8字模式子状态:
 *   F8_DRIVE  : 循迹中 (有黑线)
 *   F8_PIVOT  : gap 原地单轮转向到本轮绝对目标角 (-39 或 +215)
 *   F8_GAPRUN : gap 转到位后, 沿目标方向直行 (前进) 到见黑线 */
typedef enum { F8_DRIVE = 0, F8_PIVOT = 1, F8_GAPRUN = 2 } fig8_state_t;
static fig8_state_t s_fig8_state = F8_DRIVE;  /* 8字当前子状态 */
static float   s_fig8_target = 0.0f;          /* 本 gap 绝对目标角 (-39 或 +215) */
static uint8_t s_fig8_gap_cnt = 0;            /* gap 次数 (偶=A→C=-39, 奇=B→D=+215) */
static uint8_t s_fig8_pivot_active = 0;       /* 当前是否在 gap 期 (PIVOT/GAPRUN, 0=循迹) */

/* (全白边走边转版: 无状态机, 每帧直接 nearest_90(yaw) 当目标, 不需 stage/frames/target) */

/* ★ 短/长按去重 (修长按开头偷切模式 bug): 本次按下是否已被当作长按处理。
 *   1=本次按下已触发长按启动, 松手前不再触发短按切模式。 */
static uint8_t s_btn_handled = 0;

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

/* (原 nearest_235 方案已废弃: 现 8字用绝对对角线目标角 -39°/+210° 交替,
 *   配合 wrap180 处理 yaw 累加。nearest_235 函数已删除。) */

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

/* nearest_fig8_gear — ★ 像 nearest_181 一样, 从四挡里
 *   选离当前 yaw 最近的挡位当 gap 目标角。不靠计数器硬切挡。
 *
 *   四挡: {A=-40, B=+40, C=+254, D=-254} (覆盖四条对角线方向)。
 *
 *   距离用 wrap180(gear - yaw) 的绝对值 (不是原始 |gear-yaw|):
 *     治 yaw 累加到 ±360 以上时乱选方向。例 yaw=+575 (=215+360 二圈):
 *       wrap180(219-575)=wrap180(-356)=+4  → 选中 219, err=4 (就近)。
 *
 *   ★ 为什么能跟对 8字顺序: 车沿弧循迹到 gap 出口时, 朝向已接近该 gap 的对角线方向,
 *     此刻"就近选挡"自然选中正确的那个, 不需要计数器记忆顺序。 */
static float nearest_fig8_gear(float yaw_deg)
{
    float eA = wrap180(FIG8_GAP_TARGET_A_DEG - yaw_deg);
    float eB = wrap180(FIG8_GAP_TARGET_B_DEG - yaw_deg);
    float eC = wrap180(FIG8_GAP_TARGET_C_DEG - yaw_deg);
    float eD = wrap180(FIG8_GAP_TARGET_D_DEG - yaw_deg);
    float aA = (eA < 0.0f) ? -eA : eA;
    float aB = (eB < 0.0f) ? -eB : eB;
    float aC = (eC < 0.0f) ? -eC : eC;
    float aD = (eD < 0.0f) ? -eD : eD;
    /* 四选最小, 依次取最近者 (平局取靠前的挡) */
    float best = FIG8_GAP_TARGET_A_DEG; float best_d = aA;
    if (aB < best_d) { best = FIG8_GAP_TARGET_B_DEG; best_d = aB; }
    if (aC < best_d) { best = FIG8_GAP_TARGET_C_DEG; best_d = aC; }
    if (aD < best_d) { best = FIG8_GAP_TARGET_D_DEG; best_d = aD; }
    return best;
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
        /* ★ 短/长按改用 hold_ticks 判定 (松手且未到阈值=短按切模式, 按住≥阈值=长按启动);
         *   仍调 check_press 推进 button 消抖状态机。修原 pressed 方案长按偷切模式 bug。 */
        button_check_press();

        if (phase == 0) {
            /*=== MENU: 车不动 ===*/
            motor_set_both(0, 0);

            /* ★ 短/长按统一用 hold_ticks 判定 (互斥):
             *   按住期间累计 hold_ticks:
             *     - 达到 BTN_HOLD_START_TICKS → 长按启动, 标记 handled 防松手再触发短按
             *     - 未达阈值就松手           → 短按, 切一次模式
             *   松手 (down==0) 复位 hold_ticks 和 handled, 等下次按下。
             *   ★ 修复原 pressed 方案 bug: 长按开头 50ms 会先触发一次 pressed 偷切模式。 */
            if (down) {
                if (++hold_ticks >= BTN_HOLD_START_TICKS) {
                    /* 长按达标: 进 RUN (锁定当前航向 yaw=0)
                     *   清 PD 状态防上次残留/首帧 D 冲击 */
                    mpu6050_reset_yaw();
                    s_last_err    = 0;
                    s_diff_smooth_f = 0.0f;
                    s_was_lost    = 0;     /* ★ 起步视为"非全白", 让首帧全白也能进 gap
                                             *   (发车即去C: 不要求先沿黑线循迹才触发) */
                    s_fig8_state  = F8_DRIVE;   /* 8字从循迹起步 */
                    s_fig8_pivot_active = 0;
                    s_fig8_gap_cnt = 0;         /* 发车从 gap0 (A→C, 目标-39°) 开始 */
                    cur_yaw   = 0.0f;
                    cur_diff  = 0;
                    cur_left  = 0;
                    cur_right = 0;
                    phase      = 1;
                    hold_ticks = 0;
                    s_btn_handled = 1;     /* 标记本次长按已处理, 防松手再触发短按 */
                    disp_tick  = 0;
                }
            } else {
                if (hold_ticks > 0 && hold_ticks < BTN_HOLD_START_TICKS && !s_btn_handled) {
                    /* 松手且未达启动阈值 → 短按切模式 (本次按下只切一次) */
                    s_run_mode = (s_run_mode == MODE_LINE) ? MODE_FIG8 : MODE_LINE;
                }
                hold_ticks = 0;
                s_btn_handled = 0;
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
                        /* 8字模式: 真从 gap 回到黑线 (pivot_active=1 表示刚走过 gap)。
                         *   ★ 每次从全白进黑线都把 yaw 归零 (以当前朝向为新的 0°基准):
                         *     下一段循迹 + 下一个 gap 选挡, 都基于这个"每段重置"的 yaw。
                         *     这样 nearest_fig8_gear 的四挡 {-40,40,254,-254} 都是相对
                         *     "进黑线瞬间朝向"的增量角度, 不受历史 yaw 累加影响 → 方向稳。
                         *   ★ pivot_active 守卫: 避免发车首帧 s_was_lost=1 误触发归零。 */
                        mpu6050_reset_yaw();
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
                    /*=== 8字模式: 全白进 gap → 单轮转到目标挡位 → 沿目标方向直行 → 见黑线 ===*/
                    if (s_was_lost == 0) {
                        /* 刚进全白: ★ 像 nearest_181 一样动态选挡 —— 根据当前 yaw
                         *   在四挡 {-40, +40, +254, -254} 里用 wrap180 距离选最近者当目标角。
                         *   不靠 gap_cnt 计数器记忆顺序: 车出 gap 时朝向已接近正确挡,
                         *   "就近选"自然选中对的那个。
                         *   ★ wrap180 距离治 yaw 累加选错方向 (原 gap_cnt%2 的隐含风险)。 */
                        cur_yaw = mpu6050_get_yaw();
                        s_fig8_target = nearest_fig8_gear(cur_yaw);
                        s_fig8_state  = F8_PIVOT;
                        s_fig8_pivot_active = 1;
                        s_diff_smooth_f = 0.0f;
                        s_was_lost = 1;
                    }

                    if (s_fig8_state == F8_PIVOT) {
                        /* 单轮转到 s_fig8_target (一个轮转, 另一个停) */
                        cur_yaw = mpu6050_get_yaw();
                        float err = wrap180(s_fig8_target - cur_yaw);
                        float rate_dps = (float)mpu6050_get_rate() / RATE_LSB_PER_DPS;
                        float turn = FIG8_PIVOT_KP * err - FIG8_PIVOT_KD * rate_dps;
                        if (turn >  FIG8_PIVOT_DIFF_MAX) turn =  FIG8_PIVOT_DIFF_MAX;
                        if (turn < -FIG8_PIVOT_DIFF_MAX) turn = -FIG8_PIVOT_DIFF_MAX;
                        s_diff_smooth_f += SMOOTH_ALPHA * (turn - s_diff_smooth_f);
                        float out = s_diff_smooth_f;

                        /* 到位判定: |err|<DONE_DEG 且 |rate|<DONE_RATE (角度到位且车真停转) */
                        if (err <= FIG8_PIVOT_DONE_DEG && err >= -FIG8_PIVOT_DONE_DEG
                            && rate_dps < FIG8_PIVOT_DONE_RATE && rate_dps > -FIG8_PIVOT_DONE_RATE) {
                            motor_set_both(0, 0);   /* 短暂停一下准备起步 */
                            s_diff_smooth_f = 0.0f;
                            s_fig8_state = F8_GAPRUN;   /* 真摆正, 去沿目标直行 */
                        } else {
                            /* ★ 单轮转向 (一个轮子转, 另一个停) — 治两轮对拉把较小轮压进死区卡死。
                             *   out<0 (顺时针, yaw减, 朝target=-39): 左轮转(前进), 右轮停
                             *   out>0 (逆时针, yaw增, 朝target=+215): 右轮转(前进), 左轮停
                             *   D 随 |out| 缩放, 保底 PIVOT_MIN(80) 越过死区。 */
                            float a = out; if (a < 0.0f) a = -a;       /* |out|, 范围 [0, DIFF_MAX=100] */
                            float D = (float)FIG8_PIVOT_MIN
                                    + a * ((float)FIG8_PIVOT_SPEED - (float)FIG8_PIVOT_MIN)
                                      / (float)FIG8_PIVOT_DIFF_MAX;
                            if (D > (float)FIG8_PIVOT_SPEED) D = (float)FIG8_PIVOT_SPEED;
                            int16_t spd = (int16_t)D;
                            if (out < 0.0f) {
                                cur_left  =  spd;   /* 左转右停 → 顺时针 (yaw减, 朝-39) */
                                cur_right = 0;
                            } else {
                                cur_left  = 0;
                                cur_right =  spd;   /* 右转左停 → 逆时针 (yaw增, 朝+215) */
                            }
                            cur_diff  = (int16_t)out;
                            motor_set_both(cur_left, cur_right);
                        }
                    } else if (s_fig8_state == F8_GAPRUN) {
                        /* 转到位后: 沿目标角直行 (前进) 到见黑线, 航向 PD 保持目标角。
                         *   ★ 加输出低通 (同 PIVOT/直线模式), 防每帧 turn 跳变引发抖动,
                         *     让纠偏平滑 → 走得直 (治"身体没摆正/走歪")。 */
                        cur_yaw = mpu6050_get_yaw();
                        float err = wrap180(s_fig8_target - cur_yaw);
                        float rate_dps = (float)mpu6050_get_rate() / RATE_LSB_PER_DPS;
                        float turn = FIG8_PIVOT_KP * err - FIG8_PIVOT_KD * rate_dps;
                        if (turn >  FIG8_PIVOT_DIFF_MAX) turn =  FIG8_PIVOT_DIFF_MAX;
                        if (turn < -FIG8_PIVOT_DIFF_MAX) turn = -FIG8_PIVOT_DIFF_MAX;
                        s_diff_smooth_f += SMOOTH_ALPHA * (turn - s_diff_smooth_f);
                        float out = s_diff_smooth_f;
                        cur_left  = (int16_t)(FIG8_GAP_DRIVE_SPEED - out);
                        cur_right = (int16_t)(FIG8_GAP_DRIVE_SPEED + out);
                        cur_diff  = (int16_t)out;
                        motor_set_both(cur_left, cur_right);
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
                    s_btn_handled = 1;     /* 防松手过程又触发 MENU 短按切模式 */
                    oled_show_string(0, 0, " MENU HOLD=GO    ");
                    oled_show_string(4, 0, " HOLD 1s TO RUN  ");
                    oled_show_string(6, 0, " STOPPED         ");
                }
            } else {
                hold_ticks = 0;
                s_btn_handled = 0;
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
                /* 8字 gap 期: 显示 PIVOT + gap 计数 (调试用, 看每次进gap的cnt) */
                static char pbuf[17];
                pbuf[0]='F';pbuf[1]='8';pbuf[2]=' ';pbuf[3]='P';pbuf[4]='V';pbuf[5]='T';
                pbuf[6]=' ';pbuf[7]='G';pbuf[8]=':';
                pbuf[9] = (char)('0' + (s_fig8_gap_cnt / 10) % 10);
                pbuf[10]= (char)('0' + (s_fig8_gap_cnt % 10));
                uint8_t i; for (i=11;i<16;i++) pbuf[i]=' ';
                pbuf[16]=0;
                oled_show_string(0, 0, pbuf);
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

            /* page6: TG = 当前模式 gap 目标角 (度, float, 左对齐)
             *   直线模式: nearest_181 (±181 就近)
             *   8字模式: 预览"若现在进 gap"的目标角 (四挡动态就近) */
            {
                static char tbuf[18];
                uint8_t n = 0;
                float tg;
                if (s_run_mode == MODE_FIG8) {
                    /* 预览"若现在进 gap"的目标角: 动态就近选 (跟实际选挡一致) */
                    tg = nearest_fig8_gear(mpu6050_get_yaw());
                } else {
                    tg = nearest_181(mpu6050_get_yaw());
                }
                tbuf[n++]='T'; tbuf[n++]='G'; tbuf[n++]=':';
                n += fmt_float_deg(tbuf + n, tg);
                while (n < 16) tbuf[n++] = ' ';
                tbuf[16] = 0;
                oled_show_string(6, 0, tbuf);
            }
        }
    }
}