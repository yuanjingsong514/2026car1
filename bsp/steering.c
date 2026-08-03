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

/* 分段步长平滑: 每拍(5ms)舵机朝目标脉宽走一步, 步长按【剩余差值】分档。
 *
 * 为什么分档: 单一步长两头不讨好 —— 步长小(4)直道柔顺但急弯追不上目标,
 * 舵角滞后→车往外飘→偏差更大→刮擦加剧→越跑越慢(正反馈); 步长大(8)弯道
 * 跟得上但直道小偏差也猛摆, 舵机打动强、车画龙。
 *
 * 分档后: 直道/微调(差值小)走小步 → 柔顺不抖; 急弯(差值大)走大步 → 快速到位。
 * 大偏差本来就要大动作, 此时用大步长不会显得"猛", 反而是必要的。
 *
 * 调参: 直道还抖 → 调小 STEP_FINE; 急弯还追不上 → 调大 STEP_COARSE 或
 *       调小 STEP_COARSE_THRESHOLD(更早进入大步档)。 */
#define STEERING_STEP_FINE          3   /* 小差值(≤FINE阈值): 每拍3μs, 直道柔顺 */
#define STEERING_STEP_MID           6   /* 中差值: 每拍6μs, 缓弯 */
#define STEERING_STEP_COARSE       11   /* 大差值(≥COARSE阈值): 每拍11μs, 急弯快速到位 */
#define STEERING_STEP_FINE_THRESHOLD    25  /* 差值≤25μs 用细步 */
#define STEERING_STEP_COARSE_THRESHOLD  90  /* 差值≥90μs 用粗步 */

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

    /* 分段步长: 按剩余差值选步长 —— 差值大(急弯)走大步快速到位,
     * 差值小(直道微调)走小步保持柔顺, 兼顾"弯道跟得上"与"直道不猛摆"。 */
    int32_t step;
    if (abs_diff <= (int32_t)STEERING_STEP_FINE_THRESHOLD) {
        step = STEERING_STEP_FINE;
    } else if (abs_diff >= (int32_t)STEERING_STEP_COARSE_THRESHOLD) {
        step = STEERING_STEP_COARSE;
    } else {
        step = STEERING_STEP_MID;
    }

    /* 不超过剩余差值, 避免越过目标来回振荡 */
    if (step > abs_diff) step = abs_diff;
    if (diff < 0) step = -step;
    gServoCurrentPulseUs = (uint16_t)((int32_t)gServoCurrentPulseUs + step);
    servoSetPulseUs(gServoCurrentPulseUs);
}

uint16_t Steering_getTargetPulseUs(void)
{
    return gServoTargetPulseUs;
}
