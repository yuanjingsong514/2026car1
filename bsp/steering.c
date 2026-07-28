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
#define SERVO_PULSE_LEFT_US   1150u
#define SERVO_PULSE_CENTER_US 1500u
#define SERVO_PULSE_RIGHT_US  1800u

/* 平滑运动步长：每次 tick 朝目标走这么多微秒。
 * 丝滑调校：50→35us/tick，舵机转向更柔、机械衔接无顿挫，
 * 满程 650us 约 19 步、5ms 主循环下 ≈95ms 走完，既顺又不拖沓。 */
#define STEERING_TICK_STEP_US 35u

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

void Steering_tick(void)
{
    if (gServoCurrentPulseUs == gServoTargetPulseUs) {
        return;
    }

    if (gServoCurrentPulseUs < gServoTargetPulseUs) {
        uint16_t remaining = gServoTargetPulseUs - gServoCurrentPulseUs;
        gServoCurrentPulseUs += (remaining < STEERING_TICK_STEP_US) ? remaining : STEERING_TICK_STEP_US;
    } else {
        uint16_t remaining = gServoCurrentPulseUs - gServoTargetPulseUs;
        gServoCurrentPulseUs -= (remaining < STEERING_TICK_STEP_US) ? remaining : STEERING_TICK_STEP_US;
    }
    servoSetPulseUs(gServoCurrentPulseUs);
}
