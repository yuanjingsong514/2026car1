/**
 * @file    gap.c
 * @brief   空白区域 (gap) 过渡状态机
 *
 * 黑线循迹为主, 全白 gap 期间切换为 MPU6050 航向保持 (Yaw PD 闭环)。
 * 进 gap 时锁定当前 Yaw 作基准; 直行保持该航向, 转弯转到 locked+delta。
 * 重新见到黑线立即切回循迹。
 *
 * 电机调用权: 同一时刻只一个模块写 motor_set_both。
 *   GAP_TRACK → line_track_run() 内部写
 *   GAP_*     → 本文件写 (不调 line_track_run)
 */

#include "gap.h"
#include "mpu6050.h"
#include "sensor.h"
#include "line_track.h"
#include "motor.h"

/*===========================================================================
 * Gap 配置表 — 按跑道模式分两张
 *
 *   ★ 本跑道 gap 过法都是"直行"(保持锁定航向直行, 不主动转弯):
 *       椭圆: 1 圆弧 + 1 gap/圈
 *       八字: 2 圆弧 + 2 gap/圈 (相切点直行过渡)
 *
 *   turn_delta_cd 仅 GAP_TYPE_TURN 用 (本跑道暂未用, 保留接口)。
 *
 *   ★ Yaw 符号标定 (首次上车): 手转车看 yaw 增减方向,
 *     如 gap 跑偏先查 yaw 方向是否反了。
 *===========================================================================*/
/* 椭圆: 1 个 gap, 直行 */
static const gap_cfg_t s_gap_table_oval[] = {
    { GAP_TYPE_STRAIGHT, 0, 0 },          /* gap#0 直行                    */
};

/* 八字: 2 个 gap, 都直行 (交叉点直行过渡) */
static const gap_cfg_t s_gap_table_fig8[] = {
    { GAP_TYPE_STRAIGHT, 0, 0 },          /* gap#0 直行                    */
    { GAP_TYPE_STRAIGHT, 0, 0 },          /* gap#1 直行                    */
};

/* 当前模式选中的表 (gap_run 通过它访问) */
static const gap_cfg_t *s_gap_table     = s_gap_table_oval;
static uint8_t          s_gap_table_len = 1;

/*===========================================================================
 * 模块内状态
 *===========================================================================*/
static gap_state_t s_state;          /* 当前状态                          */
static gap_mode_t  s_mode;           /* 当前跑道模式                      */
static uint8_t     s_lost_cnt;       /* 连续全白帧计数                    */
static uint8_t     s_exit_cnt;       /* 重捕黑线确认帧计数 (出 gap 用)    */
static uint8_t     s_gap_index;      /* 配置表索引 (每次进 gap 读一项)    */
static uint16_t    s_gap_frames;     /* gap 内已持续帧数 (看门狗)         */
static int32_t     s_target_cd;      /* 转弯目标 yaw (locked + delta)     */
static int32_t     s_last_err;       /* Yaw PD 微分项                     */
static int16_t     s_gap_speed;      /* 当前 gap 速度                     */
static int16_t     s_debug_diff;     /* 遥测: 上次 PD 差速                */

/* Yaw 滑动平均 (进 gap 时锁定用, 平滑弧线末端角速度)
 *   弧线末端车还带转向角速度, 瞬时 yaw 是"倾斜值"。
 *   维护 8 帧(40ms) yaw 环形缓冲, 进 gap 时取平均 → 抵消末端倾斜。 */
#define YAW_HIST_LEN             8
static int32_t    s_yaw_hist[YAW_HIST_LEN];
static uint8_t    s_yaw_hist_idx;       /* 环形缓冲写指针                    */

/*===========================================================================
 * 工具: int32 限幅
 *===========================================================================*/
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/*===========================================================================
 * 初始化
 *===========================================================================*/
void gap_init(void)
{
    s_state      = GAP_TRACK;
    s_mode       = GAP_MODE_OVAL;
    s_lost_cnt   = 0;
    s_exit_cnt   = 0;
    s_gap_index  = 0;
    s_gap_frames = 0;
    s_target_cd  = 0;
    s_last_err   = 0;
    s_gap_speed  = GAP_DEFAULT_SPEED;
    s_debug_diff = 0;
    s_gap_table     = s_gap_table_oval;
    s_gap_table_len = 1;
    /* 清 yaw 历史缓冲 (进 gap 取平均用) */
    {
        uint8_t i;
        for (i = 0; i < YAW_HIST_LEN; i++) s_yaw_hist[i] = 0;
        s_yaw_hist_idx = 0;
    }
}

/*===========================================================================
 * 设置跑道模式 (MENU 选定后调)
 *   会切换 gap 表 + 复位索引, 不动当前 state (调用方应在 MENU 态调)
 *===========================================================================*/
void gap_set_mode(gap_mode_t mode)
{
    s_mode = mode;
    if (mode == GAP_MODE_FIG8) {
        s_gap_table     = s_gap_table_fig8;
        s_gap_table_len = sizeof(s_gap_table_fig8) / sizeof(s_gap_table_fig8[0]);
    } else {
        s_gap_table     = s_gap_table_oval;
        s_gap_table_len = sizeof(s_gap_table_oval) / sizeof(s_gap_table_oval[0]);
    }
    /* 复位索引, 下次从第 0 个 gap 开始 */
    s_gap_index = 0;
    s_lost_cnt  = 0;
    s_exit_cnt  = 0;
}

gap_mode_t gap_get_mode(void) { return s_mode; }

/*===========================================================================
 * 停车
 *===========================================================================*/
void gap_stop(void)
{
    motor_set_both(0, 0);
    s_state      = GAP_TRACK;
    s_lost_cnt   = 0;
    s_exit_cnt   = 0;
    s_gap_frames = 0;
}

/*===========================================================================
 * 进入 gap: 锁定 yaw 基准 + 读配置表 + 切状态
 *
 *   ★ 锁定值用前 YAW_HIST_LEN 帧的 yaw 平均 (2026-07-19):
 *     弧线末端车还带转向角速度, 瞬时 yaw 是"倾斜值", 直接锁会斜着冲 gap。
 *     取 40ms 平均 → 抵消末端瞬时倾斜, 锁定"刚刚那段路的整体航向"。
 *===========================================================================*/
static void enter_gap(void)
{
    const gap_cfg_t *g;
    int32_t yaw_avg = 0;
    uint8_t i;
    if (s_gap_table_len == 0) {           /* 无配置: 当直行处理        */
        s_state = GAP_STRAIGHT;
        s_gap_speed = GAP_DEFAULT_SPEED;
        return;
    }
    g = &s_gap_table[s_gap_index];

    /* 取最近 YAW_HIST_LEN 帧 yaw 平均作为锁定基准 (平滑末端倾斜) */
    for (i = 0; i < YAW_HIST_LEN; i++) yaw_avg += s_yaw_hist[i];
    yaw_avg /= YAW_HIST_LEN;
    mpu6050_lock_yaw();                   /* 仍调 lock_yaw (写 s_yaw_locked) */
    /* 用平均值覆盖锁定值 (mpu6050_get_locked_yaw 返回这个) */
    /* mpu6050_lock_yaw 锁的是瞬时值, 这里需要外部设平均 → 直接用 yaw_avg 做 target */
    s_last_err   = 0;                    /* 清 PD 微分                */
    s_exit_cnt   = 0;                    /* 清重捕确认计数            */
    s_gap_frames = 0;                    /* 看门狗计数                */
    s_gap_speed  = (g->speed != 0) ? g->speed : GAP_DEFAULT_SPEED;

    if (g->type == GAP_TYPE_TURN) {
        s_target_cd = yaw_avg + g->turn_delta_cd;
        s_state     = GAP_TURN;
    } else {
        s_target_cd = yaw_avg;            /* 直行=保持平均航向         */
        s_state     = GAP_STRAIGHT;
    }
}

/*===========================================================================
 * Yaw PD 闭环 (GAP_STRAIGHT / GAP_TURN 共用, 仅 target 不同)
 *
 *   err  = target - yaw         (centidegree)
 *   diff = (err*Kp) + (derr*Kd) (PWM)
 *
 *   ★ 电机极性 (2026-07-19 二次确认):
 *     yaw 符号: 逆时针为正 (CCW+, 手转标定), 芯片水平朝上。
 *     err>0 (yaw 偏小, 车顺时针偏) → 需逆时针回正 → 实测左快右慢才对。
 *     即 left=speed+diff, right=speed-diff。
 *     (首次试 speed-diff/+diff 说方向反, 实测确认应为本配置)
 *===========================================================================*/
static void gap_yaw_control(int32_t target)
{
    int32_t yaw    = mpu6050_get_yaw();
    int32_t err    = target - yaw;

    /* ★ 死区: |err| < YAW_DEADBAND 时视为噪声, 不修正 (避免 gap 内微颤) */
    if (err > YAW_DEADBAND || err < -YAW_DEADBAND) {
        int32_t derr   = err - s_last_err;
        s_last_err     = err;

        int32_t diff_p = (err  * YKP_NUM) >> YKP_SHIFT;
        int32_t diff_d = (derr * YKD_NUM) >> YKD_SHIFT;
        int32_t diff   = clamp_i32(diff_p + diff_d, -GAP_DIFF_MAX, GAP_DIFF_MAX);

        s_debug_diff = (int16_t)diff;

        /* err>0 (车顺时针偏) → 需逆时针回正 → 左快右慢 */
        motor_set_both((int16_t)(s_gap_speed + diff),
                       (int16_t)(s_gap_speed - diff));
    } else {
        /* 死区内: 直行, 清微分状态 (出死区时不产生大冲击) */
        s_last_err  = err;
        s_debug_diff = 0;
        motor_set_both(s_gap_speed, s_gap_speed);
    }
}

/*===========================================================================
 * 主分发 (每 5ms 调一次)
 *===========================================================================*/
void gap_run(void)
{
    /* ① yaw 积分已由 TIMG12 中断精确处理 (每 5ms), 这里不重复调用
     *    (旧版主循环调, 周期不准导致 90° 只积 1000; 改定时器中断后精确) */

    /* ② 更新 yaw 历史缓冲 (TRACK/GAP 都更新, 进 gap 时取平均用) */
    s_yaw_hist[s_yaw_hist_idx] = mpu6050_get_yaw();
    s_yaw_hist_idx = (uint8_t)((s_yaw_hist_idx + 1) % YAW_HIST_LEN);

    uint8_t bc = sensor_get_black_count();

    switch (s_state) {

    case GAP_TRACK:
        /* line_track 独占电机 */
        line_track_run();

        if (bc == 0) {
            if (++s_lost_cnt >= GAP_ENTER_FRAMES) {
                s_lost_cnt = 0;
                enter_gap();             /* → GAP_STRAIGHT / GAP_TURN */
            }
        } else {
            s_lost_cnt = 0;              /* 见黑立即清防抖计数        */
        }
        break;

    case GAP_STRAIGHT:
    case GAP_TURN:
        /* gap 期间: Yaw PD 闭环 */
        gap_yaw_control(s_target_cd);
        s_gap_frames++;

        /* 看门狗: 超时未重捕黑线 → 停车防失控 */
        if (s_gap_frames >= GAP_WATCHDOG_FRAMES) {
            gap_stop();
            break;
        }

        /* 出 gap: 黑线重捕 + 持续 GAP_EXIT_FRAMES 帧确认 (防单帧干扰) */
        if (bc >= GAP_EXIT_BLACKS) {
            if (++s_exit_cnt >= GAP_EXIT_FRAMES) {
                line_track_reset();      /* 清 line_track 旧位置, 防 PD 猛拉 */
                s_gap_index = (uint8_t)((s_gap_index + 1) % s_gap_table_len);
                s_lost_cnt  = 0;
                s_exit_cnt  = 0;
                s_state     = GAP_TRACK;
            }
        } else {
            s_exit_cnt = 0;              /* 又丢线, 重新确认            */
        }
        break;

    default:
        s_state = GAP_TRACK;
        break;
    }
}

/*===========================================================================
 * 遥测
 *===========================================================================*/
void gap_get_debug(int32_t *yaw, int32_t *target,
                   int16_t *diff, uint8_t *state, uint8_t *lost_cnt,
                   uint8_t *gap_index)
{
    if (yaw)      *yaw       = mpu6050_get_yaw();
    if (target)   *target    = s_target_cd;
    if (diff)     *diff      = s_debug_diff;
    if (state)    *state     = (uint8_t)s_state;
    if (lost_cnt) *lost_cnt  = s_lost_cnt;
    if (gap_index)*gap_index = s_gap_index;
}
