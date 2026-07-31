/**
 * @file    steering.c
 * @brief   舵机转向控制 — MG996R 或兼容舵机, PWM 驱动
 *
 * PWM_SERVO (TIMA1): CC0=PA28, 50Hz (20ms 周期)
 * 脉宽标定值（跟 ackermann_car 同一颗舵机）：
 *   最左 1150us · 中间 1500us · 最右 1800us
 *
 * 平滑运动：每次 Steering_tick() 走一步，由主循环节奏驱动。
 */

#include "steering.h"
#include "ti_msp_dl_config.h"

/* 舵机脉宽标定值（微秒） */
#define SERVO_PULSE_LEFT_US   1000u
#define SERVO_PULSE_CENTER_US 1500u
#define SERVO_PULSE_RIGHT_US  1750u   /* 右打满 1750μs（原1800，探头9满舵值）*/

/* 平滑运动：Steering_tick() 用一阶低通(系数0.3)朝目标脉宽逼近，
 * 大跳变起步快、接近目标渐慢，比固定步长更柔。 */

/* 固定步长平滑(一级一级): 每拍(5ms)舵机朝目标脉宽走 STEERING_STEP_US,
 * 不超过剩余差值。入弯时舵机台阶式渐进, 不会锚点间跳变猛摆。
 * 步长越大到位越快但越接近直跳; 越小越柔但到位越慢。 */
#define STEERING_STEP_US       5u

/* 机械死区补偿(停止死区): 目标与实际脉宽容差 ≤ 此值时直接对齐并停,
 * 消除末端来回跳的振荡。 */
#define STEERING_DEADBAND_US    5u

/* 舵机当前实际脉宽，初值跟 SysConfig 里 ccValue 的初始值一致 */
static uint16_t gServoCurrentPulseUs = SERVO_PULSE_CENTER_US;

/* 目标脉宽，由 Steering_setAngle() / Steering_holdCenter() 更新 */
static uint16_t gServoTargetPulseUs = SERVO_PULSE_CENTER_US;

static void servoSetPulseUs(uint16_t pulseUs)
{
    DL_TimerA_setCaptureCompareValue(PWM_SERVO_INST, pulseUs, DL_TIMER_CC_0_INDEX);
}

/* steerRatio（-1=打满左，0=直行，+1=打满右）分段线性插值到脉宽。
 * 左右不对称（中到左350us、中到右300us）天然处理。 */
static uint16_t pulseFromSteerRatio(float steerRatio)
{
    if (steerRatio < 0.0f) {
        float t = -steerRatio;
        float span = (float)SERVO_PULSE_CENTER_US - (float)SERVO_PULSE_LEFT_US;
        return (uint16_t)((float)SERVO_PULSE_CENTER_US - t * span);
    } else {
        float t = steerRatio;
        float span = (float)SERVO_PULSE_RIGHT_US - (float)SERVO_PULSE_CENTER_US;
        return (uint16_t)((float)SERVO_PULSE_CENTER_US + t * span);
    }
}

void Steering_init(void)
{
    DL_TimerA_startCounter(PWM_SERVO_INST);
}

void Steering_setAngle(float steerRatio)
{
    if (steerRatio < -1.0f) steerRatio = -1.0f;
    if (steerRatio >  1.0f) steerRatio =  1.0f;
    gServoTargetPulseUs = pulseFromSteerRatio(steerRatio);
}

void Steering_holdCenter(void)
{
    gServoTargetPulseUs = SERVO_PULSE_CENTER_US;
}

void Steering_setPulseUs(uint16_t pulseUs)
{
    /* 直接设目标脉宽，绕过 pulseFromSteerRatio 的 [-1,+1]→[1000,1800] 限幅。
     * 由 Steering_tick() 平滑逼近，调用方负责确保 pulseUs 在舵机机械安全范围内。 */
    gServoTargetPulseUs = pulseUs;
}

void Steering_tick(void)
{
    int32_t diff = (int32_t)gServoTargetPulseUs - (int32_t)gServoCurrentPulseUs;
    int32_t abs_diff = (diff >= 0) ? diff : -diff;

    /* 死区内直接对齐停, 消除末端振荡 */
    if (abs_diff <= (int32_t)STEERING_DEADBAND_US) {
        if (diff == 0) return;
        gServoCurrentPulseUs = gServoTargetPulseUs;
        servoSetPulseUs(gServoCurrentPulseUs);
        return;
    }

    /* 固定步长平滑: 每拍朝目标走 STEERING_STEP_US, 不超过剩余差值。
     * 一级一级台阶式渐进, 治入弯锚点跳变导致的舵机猛摆。 */
    int32_t step = (abs_diff < (int32_t)STEERING_STEP_US) ? abs_diff : (int32_t)STEERING_STEP_US;
    if (diff < 0) step = -step;
    gServoCurrentPulseUs = (uint16_t)((int32_t)gServoCurrentPulseUs + step);
    servoSetPulseUs(gServoCurrentPulseUs);
}

uint16_t Steering_getTargetPulseUs(void)
{
    return gServoTargetPulseUs;
}
