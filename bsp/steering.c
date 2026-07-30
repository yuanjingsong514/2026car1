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

/* 机械死区补偿(停止死区)：目标与实际脉宽容差 ≤ 此值时直接对齐并停，
 * 不再每拍强制走1μs —— 消除"到位后±1μs来回跳"的振荡(MG996R虚位也吞掉)。
 * 实车若仍抖可调大(如5),若到位不够准可调小(如2)。参考 ackermann_car。 */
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

    /* 机械死区补偿: 目标与实际容差 ≤ STEERING_DEADBAND_US → 直接对齐并停。
     * 避免一阶低通在末端算出 step<1 时强制±1, 在目标附近来回跳产生振荡。 */
    int32_t abs_diff = (diff >= 0) ? diff : -diff;
    if (abs_diff <= (int32_t)STEERING_DEADBAND_US) {
        if (diff == 0) {
            return;                       /* 已到位, 不动 */
        }
        gServoCurrentPulseUs = gServoTargetPulseUs;   /* 死区内一步到位, 停 */
        servoSetPulseUs(gServoCurrentPulseUs);
        return;
    }

    /* 一阶低通滤波: 每步朝目标走剩余差的 30%(系数 0.3)。
     * 大跳变起步快、越接近目标越慢 = 指数曲线, 比固定步长更柔。
     * 整数实现 step = diff*3/10; 末端由上面死区收口, 不再强制±1。 */
    int32_t step = (diff * 3) / 10;
    gServoCurrentPulseUs = (uint16_t)((int32_t)gServoCurrentPulseUs + step);
    servoSetPulseUs(gServoCurrentPulseUs);
}
