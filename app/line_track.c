/**
 * @file    line_track.c
 * @brief   循迹控制 — PD 控制 (整数移位) + PWM 限幅 (恒定基础速度百分比)
 *
 * 速度域从原始 PWM 值 (0~1000) 改为百分比 (-100~+100)，
 * 输出改为 Motor_setSpeed() (AT8236 电机驱动)。
 *
 * PD 控制逻辑和丢线处理保持不变。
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
static int16_t  s_pos_filt;           /* 位置低通滤波值                      */
static int16_t  s_base_speed;          /* 基础速度 (百分比)                  */

/*--- 丢线冻结: 记录丢线前最后一次有效的左右轮输出，丢线期间原样复用 ---*/
static int16_t  s_last_left_pct;      /* 上次有效左轮百分比                  */
static int16_t  s_last_right_pct;     /* 上次有效右轮百分比                  */
static bool     s_have_last_output;   /* 是否已有有效输出可供冻结            */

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

    s_last_left_pct   = 0;
    s_last_right_pct  = 0;
    s_have_last_output = false;

    s_debug_p_term = 0;
    s_debug_d_term = 0;
    s_debug_base   = LINE_BASE_SPEED;
    s_debug_diff   = 0;
    s_debug_lost   = 0;
}

void line_track_set_base_speed(int16_t s)
{
    if (s > 5 && s <= LINE_MAX_SPEED) {
        s_base_speed = s;
    }
}

void line_track_set_pos_pid(float kp, float ki, float kd)
{
    /* 浮点接口保留兼容, 实际 PD 由整数移位宏决定 */
    (void)kp; (void)ki; (void)kd;
}

void line_track_stop(void)
{
    Motor_setSpeed(0, 0);
}

void line_track_reset(void)
{
    s_last_position = 0;
    s_pos_filt      = 0;
    s_last_left_pct   = 0;
    s_last_right_pct  = 0;
    s_have_last_output = false;
    s_debug_p_term  = 0;
    s_debug_d_term  = 0;
    s_debug_diff    = 0;
    s_debug_lost    = 0;
}

/*===========================================================================
 * 限幅到 [min, max] (百分比域)
 *===========================================================================*/
static int16_t clamp_pct(int16_t val, int16_t lo, int16_t hi)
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
    int16_t diff_p, diff_d, diff_raw, diff;
    int16_t left_pct, right_pct;

    /*--- 读传感器 ---*/
    position = sensor_calc_position();

    /*--- 全白丢线: 冻结上次有效输出 (位置/速度/姿态全部保持) ---
     * ★ 关键改动: 丢线时不再用 s_last_position 代入 PD 重算（那样位置会在
     *   滤波中持续漂移、速度跟着突变产生顿挫），而是直接复用丢线前最后一次
     *   有效的左右轮百分比。小车完全沿用丢线前的姿态滑行，等重新压到线再接管。
     *   首次上电从未压到线时无历史输出，则以基础速度直行兜底。 */
    if (sensor_get_black_count() == 0) {
        s_debug_lost = 1;
        if (s_have_last_output) {
            left_pct  = s_last_left_pct;
            right_pct = s_last_right_pct;
        } else {
            left_pct  = s_base_speed;
            right_pct = s_base_speed;
        }
        g_telem_pos   = s_last_position;   /* 遥测显示上次位置，便于观察冻结 */
        g_telem_left  = left_pct;
        g_telem_right = right_pct;
        Motor_setSpeed(left_pct, right_pct);
        return;                            /* 跳过 PD，原样保持上次输出 */
    }
    s_debug_lost = 0;

    /*--- 位置低通滤波 (治左右小幅快抖) ---
     * 丝滑调校：系数 3/8→2/8，截止频率更低，更彻底地滤掉传感器噪声，
     * PD 输出更平滑。响应稍慢但配合下面 D 项减半正好补偿。 */
    s_pos_filt += (int16_t)(((position - s_pos_filt) * 2) >> 3);
    position = s_pos_filt;

    /*--- 位置变化量 (D 项用) ---*/
    delta = position - s_last_position;
    s_last_position = position;

    /*--- PD 计算 (整数移位, 无浮点) ---*/
    diff_p = (int16_t)((position * KP_NUM) >> KP_SHIFT);
    diff_d = (int16_t)((delta    * KD_NUM) >> KD_SHIFT);
    diff_raw = diff_p + diff_d;

    /*--- 缩放到百分比域 ---
     * diff_raw 范围约 -200~+200, 百分比域目标约 -30~+30
     * diff = diff_raw * DIFF_SCALE_NUM >> DIFF_SCALE_SHIFT */
    diff = (int16_t)((diff_raw * DIFF_SCALE_NUM) >> DIFF_SCALE_SHIFT);

    /*--- 差速量限幅: |diff|≤LINE_MAX_DIFF, 限制内外轮百分比之差最大20% ---*/
    diff = clamp_pct(diff, -LINE_MAX_DIFF, LINE_MAX_DIFF);

    /*--- 左右 PWM 百分比 (外侧轮保持基础速度, 内侧轮减速) ---*/
    if (diff > 0) {
        left_pct  = s_base_speed;
        right_pct = s_base_speed - diff;
    } else {
        right_pct = s_base_speed;
        left_pct  = s_base_speed + diff;
    }

    /*--- PWM 限幅 [LINE_MIN_SPEED, LINE_MAX_SPEED] ---*/
    left_pct  = clamp_pct(left_pct,  LINE_MIN_SPEED, LINE_MAX_SPEED);
    right_pct = clamp_pct(right_pct, LINE_MIN_SPEED, LINE_MAX_SPEED);

    /*--- 记录本次有效输出，供下次丢线冻结复用 ---*/
    s_last_left_pct   = left_pct;
    s_last_right_pct  = right_pct;
    s_have_last_output = true;

    /*--- 调试快照 ---*/
    s_debug_p_term = diff_p;
    s_debug_d_term = diff_d;
    s_debug_base   = s_base_speed;
    s_debug_diff   = diff;

    /*--- 遥测 (百分比值) ---*/
    g_telem_pos   = position;
    g_telem_left  = left_pct;
    g_telem_right = right_pct;

    /*--- 输出到 AT8236 电机 ---*/
    Motor_setSpeed(left_pct, right_pct);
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
