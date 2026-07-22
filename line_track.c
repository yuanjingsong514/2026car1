/**
 * @file    line_track.c
 * @brief   循迹控制 — PD 控制 (整数移位) + PWM 限幅 (恒定基础速度)
 *
 * 基于 "最完美循迹" (提交 562d679) 的恒定速度风格:
 *
 *   传感器位置 ──→ P+D ──→ 差速量 ──→ 限幅 ──→ 左右电机
 *                     ↑
 *                基础速度 200 (全程恒定)
 *
 *   全程基础速度恒定 200 (最完美循迹基线), 在其基础上加入 D 项 (微分先行):
 *     P 项: diff_p = (pos * KP_NUM) >> KP_SHIFT          →  Kp = 0.375
 *     D 项: diff_d = ((pos - last_pos) * KD_NUM) >> KD_SHIFT  →  Kd = 1.0
 *
 *   D 项对位置(测量值)微分, 位置快速变化(入弯)时产生预判反向力矩,
 *   提前修正, 减少过冲和 S 形摆动。
 *
 *   全白丢线时, 用上次位置代入同公式 (无缝过渡), 与最完美循迹一致。
 */

#include "line_track.h"
#include "sensor.h"
#include "motor.h"
#include "pid.h"

/* 遥测变量 (main.c 定义, 此处更新) */
extern volatile int16_t g_telem_pos;
extern volatile int16_t g_telem_left;
extern volatile int16_t g_telem_right;

/*===========================================================================
 * 状态
 *===========================================================================*/
static int16_t  s_last_position;       /* 上次位置 (D 项微分 + 全白兜底)   */
static int16_t  s_pos_filt;           /* 位置低通滤波值 (治传感器跳变→D项尖峰→抖) */
static int16_t  s_base_speed;          /* 基础速度 (恒定 200)              */

/*===========================================================================
 * 调试快照 — 每个控制周期更新, 供 main.c 遥测读取
 *===========================================================================*/
static int16_t  s_debug_p_term;        /* P 项贡献                        */
static int16_t  s_debug_d_term;        /* D 项贡献                        */
static int16_t  s_debug_base;          /* 当前基础速度                    */
static int16_t  s_debug_diff;          /* PD 输出差速量                   */
static uint8_t  s_debug_lost;          /* 丢线标志 (0=正常, 1=丢线中)      */

void line_track_init(void)
{
    s_last_position = 0;
    s_pos_filt      = 0;
    s_base_speed    = LINE_BASE_SPEED;

    s_debug_p_term = 0;
    s_debug_d_term = 0;
    s_debug_base   = LINE_BASE_SPEED;
    s_debug_diff   = 0;
    s_debug_lost   = 0;
}

/*===========================================================================
 * 运行时可调接口
 *===========================================================================*/
void line_track_set_base_speed(int16_t s)
{
    if (s > 50 && s <= LINE_MAX_SPEED) {
        s_base_speed = s;
    }
}

void line_track_set_pos_pid(float kp, float ki, float kd)
{
    /* 浮点接口保留兼容, 实际 PD 由整数移位宏 (KP_NUM/KP_SHIFT 等) 决定 */
    (void)kp; (void)ki; (void)kd;
}

void line_track_stop(void)
{
    motor_set_both(0, 0);
}

void line_track_reset(void)
{
    s_last_position = 0;
    s_pos_filt      = 0;
    s_debug_p_term  = 0;
    s_debug_d_term  = 0;
    s_debug_diff    = 0;
    s_debug_lost    = 0;
}

/*===========================================================================
 * 限幅到 [min, max]
 *===========================================================================*/
static int16_t clamp_pwm(int16_t val, int16_t lo, int16_t hi)
{
    if (val > hi) return hi;
    if (val < lo) return lo;
    return val;
}

/*===========================================================================
 * 循迹主循环 (每 5ms 调用一次)
 *===========================================================================*/
void line_track_run(void)
{
    int16_t position;
    int16_t delta;
    int16_t diff_p, diff_d, diff;
    int16_t left_pwm, right_pwm;

    /*--- 读传感器 ---*/
    position = sensor_calc_position();

    /*--- 全白丢线: 用上次位置代入同公式 (无缝过渡, 同最完美循迹) ---
     *   不返回 LOST, 也不停车, 而是沿用上一次的修正方向,
     *   让小车顺着惯性继续找回线, 避免断档打齿。 */
    if (sensor_get_black_count() == 0) {
        position = s_last_position;
        s_debug_lost = 1;
    } else {
        s_debug_lost = 0;
    }

    /*--- ★ 位置低通滤波 (治左右小幅快抖) ---
     *   12路传感器位置是离散跳变的 (黑线从一个探头移到相邻, pos跳变),
     *   导致 D 项 delta 产生大尖峰 → 电机猛拉 → 高频抖。
     *   一阶 IIR 平滑位置: pos_filt += (pos - pos_filt) * 3 / 8
     *   alpha=3/8=0.375 (约2~3帧收敛, 既平滑跳变又不滞后太多)。 */
    s_pos_filt += (int16_t)(((position - s_pos_filt) * 3) >> 3);
    position = s_pos_filt;

    /*--- 位置变化量 (D 项用) ---*/
    delta = position - s_last_position;
    s_last_position = position;

    /*--- ★ PD 计算 (整数移位, 无浮点) ---
     *   P 项: 偏离中心的比例修正
     *   D 项: 位置变化速度的预判修正 (微分先行, 减少 S 形摆动)
     *
     *   符号: pos>0 (车偏左) → 需要 right = base - diff, left = base + diff
     *        pos<0 (车偏右) → 反之。diff 自动带正负号, 无需额外处理。 */
    diff_p = (int16_t)((position * KP_NUM) >> KP_SHIFT);
    diff_d = (int16_t)((delta    * KD_NUM) >> KD_SHIFT);
    diff   = diff_p + diff_d;

    /*--- 左右 PWM (★ 减速调整: 外轮保持基础速度, 只内轮减速) ---
     *   原: left=base+diff, right=base-diff (外轮加速到300, 内轮减速到80)
     *   现: 外侧轮保持 base 不加速, 只让内侧轮减速。
     *   diff>0 (车偏左, 需右转回正) → 右轮内侧减速, 左轮外侧保持 base
     *   diff<0 (车偏右, 需左转回正) → 左轮内侧减速, 右轮外侧保持 base
     *   ★ 好处: 转弯整体降速, 更稳不冲出弯道 (不再外轮冲到300)。 */
    if (diff > 0) {
        left_pwm  = s_base_speed;             /* 外侧保持基础速度 */
        right_pwm = s_base_speed - diff;      /* 内侧减速 */
    } else {
        right_pwm = s_base_speed;             /* 外侧保持基础速度 */
        left_pwm  = s_base_speed + diff;      /* diff<0, +diff=减速 */
    }

    /*--- PWM 限幅 [LINE_MIN_SPEED, LINE_MAX_SPEED] ---
     *   外轮=base=200 (不超300), 内轮最小 80 (防完全停转) */
    left_pwm  = clamp_pwm(left_pwm,  LINE_MIN_SPEED, LINE_MAX_SPEED);
    right_pwm = clamp_pwm(right_pwm, LINE_MIN_SPEED, LINE_MAX_SPEED);

    /*--- 调试快照 ---*/
    s_debug_p_term = diff_p;
    s_debug_d_term = diff_d;
    s_debug_base   = s_base_speed;
    s_debug_diff   = diff;

    /*--- 遥测 ---*/
    g_telem_pos   = position;
    g_telem_left  = left_pwm;
    g_telem_right = right_pwm;

    /*--- 输出到电机 ---*/
    motor_set_both(left_pwm, right_pwm);
}

/*===========================================================================
 * 获取 PD 调试信息 (供 main.c 串口遥测)
 *===========================================================================*/
void line_track_get_debug(int16_t *p_term, int16_t *d_term,
                          int16_t *base, int16_t *diff, uint8_t *lost)
{
    if (p_term) *p_term = s_debug_p_term;
    if (d_term) *d_term = s_debug_d_term;
    if (base)   *base   = s_debug_base;
    if (diff)   *diff   = s_debug_diff;
    if (lost)   *lost   = s_debug_lost;
}
