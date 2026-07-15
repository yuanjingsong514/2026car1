/**
 * @file    line_track.c
 * @brief   循迹控制 — 位置PD控制 (微分先行) + PWM变化率限制
 *
 *   传感器位置 ──→ 位置PD ──→ 差速量 ──→ 限幅 ──→ PWM斜坡 ──→ 电机
 *
 *   D项采用"微分先行"(对测量值微分):
 *     D_term = -Kd * (meas(k) - meas(k-1)) / dt
 *   当位置快速偏离中心(入弯)时，D项产生预判反向力矩，提前修正。
 *
 *   PWM斜坡: 每周期最多变化 PWM_RAMP_STEP，避免速度突变导致:
 *     - 车轮打滑
 *     - 车身晃动
 *     - 出弯加速突兀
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
 * PD 控制器 (位置环, 使用 pid.c 的 PID 实现)
 *===========================================================================*/
static pid_t s_pos_pid;

/*===========================================================================
 * 状态
 *===========================================================================*/
static int16_t  s_last_position;
static uint16_t s_lost_count;
static int16_t  s_base_speed;         /* 运行时可调基础速度 */
static int16_t  s_cur_left_pwm;       /* 当前左轮PWM (用于ramp) */
static int16_t  s_cur_right_pwm;      /* 当前右轮PWM (用于ramp) */

/*===========================================================================
 * PWM 斜坡限制 — 每周期最多变化 step 个单位
 *===========================================================================*/
static int16_t ramp_pwm(int16_t current, int16_t target, int16_t step)
{
    int16_t delta = target - current;
    if (delta > step)       return current + step;
    if (delta < -step)      return current - step;
    return target;
}

/*===========================================================================
 * 弯道动态速度 — 根据 |position| 分段线性调整基础速度
 *
 *   |pos| ≤ CURVE_MILD_THR           → 直道全速 (CURVE_SPEED_HIGH)
 *   CURVE_MILD_THR < |pos| ≤ CURVE_SHARP_THR → 线性过渡
 *   |pos| > CURVE_SHARP_THR           → 急弯低速 (CURVE_SPEED_LOW)
 *
 *   例: |pos|=250 → base = 400 - (250-150)*(400-120)/(350-150) = 330
 *===========================================================================*/
static int16_t calc_curve_speed(int16_t position)
{
    int16_t abs_pos = (position < 0) ? -position : position;

    if (abs_pos <= CURVE_MILD_THR) {
        return CURVE_SPEED_HIGH;
    } else if (abs_pos >= CURVE_SHARP_THR) {
        return CURVE_SPEED_LOW;
    } else {
        /* 线性插值: high → low */
        int16_t frac = (int16_t)(((int32_t)(abs_pos - CURVE_MILD_THR)
                                * (CURVE_SPEED_HIGH - CURVE_SPEED_LOW))
                               / (CURVE_SHARP_THR - CURVE_MILD_THR));
        return CURVE_SPEED_HIGH - frac;
    }
}

void line_track_init(void)
{
    s_last_position = 0;
    s_lost_count    = 0;
    s_base_speed    = LINE_BASE_SPEED;
    s_cur_left_pwm  = 0;
    s_cur_right_pwm = 0;

    /* 初始化位置 PD: Kp=1.2, Ki=0.02, Kd=3.0 */
    pid_init(&s_pos_pid,
             POS_KP_DEFAULT, POS_KI_DEFAULT, POS_KD_DEFAULT,
             0.0f,                    /* setpoint = 0 (黑线居中)     */
             POS_OUT_LIMIT,           /* 输出限幅 ±500               */
             POS_INT_LIMIT);          /* 积分限幅 ±200               */

    /* ★ 关键: 微分先行 — D项对测量值(位置)微分, 而非误差微分
     *   位置快速偏离 → D项产生预判力矩, 不等误差变大就提前修正 */
    s_pos_pid.derivative_on_measurement = true;
}

/*===========================================================================
 * 运行时可调接口 (供串口 PID 调参使用)
 *===========================================================================*/
void line_track_set_base_speed(int16_t s)
{
    if (s > 50 && s <= LINE_MAX_SPEED) {
        s_base_speed = s;
    }
}

void line_track_set_pos_pid(float kp, float ki, float kd)
{
    pid_set_params(&s_pos_pid, kp, ki, kd);
}

void line_track_set_spd_pid(float a, float b, float c)
{
    (void)a; (void)b; (void)c;   /* 速度环预留 */
}

line_track_t* line_track_get_instance(void)
{
    return NULL;
}

void line_track_stop(void)
{
    s_cur_left_pwm  = 0;
    s_cur_right_pwm = 0;
    motor_set_both(0, 0);
}

/*===========================================================================
 * 循迹主循环 (每 5ms 调用一次, dt=0.005s)
 *===========================================================================*/
void line_track_run(void)
{
    int16_t position;
    int16_t diff;
    int16_t left_pwm, right_pwm;
    int16_t base = CURVE_SPEED_HIGH;   /* 默认直道速度, 下面动态调整 */

    /*--- 读传感器 ---*/
    position = sensor_calc_position();

    /*--- 丢线处理 ---*/
    if (position == SENSOR_POSITION_LOST) {
        s_lost_count++;
        if (s_lost_count > 200) {
            /* 丢线超1秒 → 半速直行 (也走ramp, 不直接跳变) */
            int16_t half = CURVE_SPEED_HIGH / 2;
            s_cur_left_pwm  = ramp_pwm(s_cur_left_pwm,  half, PWM_RAMP_STEP);
            s_cur_right_pwm = ramp_pwm(s_cur_right_pwm, half, PWM_RAMP_STEP);
            motor_set_both(s_cur_left_pwm, s_cur_right_pwm);
            return;
        }
        position = s_last_position;
    } else {
        s_lost_count = 0;
    }
    s_last_position = position;

    /*--- ★ 弯道动态降速: |pos|越大→速度越低, 入弯前自动减速 ---*/
    base = calc_curve_speed(position);

    /*--- ★ 位置PD计算差速量 (dt=5ms=0.005s) ---
     *   D项(微分先行)在位置快速变化时产生预判力矩:
     *   - 入弯 → 位置快速偏离中心 → D项提前加大差速 → 不等偏移变大就修正
     *   - 直道 → 位置稳定 → D项≈0, P项主导小幅度修正           */
    diff = (int16_t)pid_calculate(&s_pos_pid, (float)position, 0.005f);

    /*--- 左右PWM ---*/
    left_pwm  = base + diff;
    right_pwm = base - diff;

    /*--- 限幅 ---*/
    if (left_pwm  > LINE_MAX_SPEED)  left_pwm  = LINE_MAX_SPEED;
    if (left_pwm  < -LINE_MAX_SPEED) left_pwm  = -LINE_MAX_SPEED;
    if (right_pwm > LINE_MAX_SPEED)  right_pwm = LINE_MAX_SPEED;
    if (right_pwm < -LINE_MAX_SPEED) right_pwm = -LINE_MAX_SPEED;

    if (left_pwm  > -LINE_MIN_SPEED && left_pwm  < LINE_MIN_SPEED) left_pwm  = 0;
    if (right_pwm > -LINE_MIN_SPEED && right_pwm < LINE_MIN_SPEED) right_pwm = 0;

    /*--- 更新遥测 (ramp后的实际输出) ---*/
    s_cur_left_pwm  = ramp_pwm(s_cur_left_pwm,  left_pwm,  PWM_RAMP_STEP);
    s_cur_right_pwm = ramp_pwm(s_cur_right_pwm, right_pwm, PWM_RAMP_STEP);

    g_telem_pos   = position;
    g_telem_left  = s_cur_left_pwm;
    g_telem_right = s_cur_right_pwm;

    /*--- 输出 (经过斜坡平滑) ---*/
    motor_set_both(s_cur_left_pwm, s_cur_right_pwm);
}
