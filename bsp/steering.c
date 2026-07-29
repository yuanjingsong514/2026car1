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
#include <math.h>

/* 舵机脉宽标定值（微秒） */
#define SERVO_PULSE_LEFT_US   1150u
#define SERVO_PULSE_CENTER_US 1500u
#define SERVO_PULSE_RIGHT_US  1800u

/* 平滑运动步长：每次 tick 朝目标走这么多微秒。
 * 实车反馈直线游龙（小幅扭），怀疑步长 80 太激进、直线小修正过冲。
 * 回调到 50（与参考工程 ackermann 一致）：满舵 350us = 7 tick = 140ms，
 * 转弯响应仍够快，直线修正不再过冲。若转弯又转不过来，再往上提。 */
#define STEERING_TICK_STEP_US 50u

/* ---- 阿克曼几何参数（移植自 ackermann_car，供 getCurrentCurvature 反推） ---- */

/* 轴距（前轮转向轴到后轮驱动轴），实测值 19.5cm（与参考工程一致） */
#define WHEELBASE_CM 19.5f

/* 打满左/右锁死角度时推车绕后轴中心走一圈的实测转弯半径。
 * 左右不对称是这套连杆的实测特性（非对称阿克曼连杆左右轮转角不一样），
 * 与参考工程 ackermann_car 一致。 */
#define TURN_RADIUS_LEFT_CM  35.0f
#define TURN_RADIUS_RIGHT_CM 40.0f

/* 打满左/右时的等效"自行车模型"转向角（弧度），Steering_init() 里算一次 */
static float gMaxSteerAngleLeftRad;
static float gMaxSteerAngleRightRad;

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

    /* 预算打满左/右锁死时的等效自行车转向角，getCurrentCurvature 反推用 */
    gMaxSteerAngleLeftRad  = atanf(WHEELBASE_CM / TURN_RADIUS_LEFT_CM);
    gMaxSteerAngleRightRad = atanf(WHEELBASE_CM / TURN_RADIUS_RIGHT_CM);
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

/* 丢线且丢线前已在转弯时用：直接把目标打到满锁，方向由 direction 符号决定
 * （正=打右满锁，负=打左满锁，调用方直接传 getCurrentCurvature() 即可，
 * 符号约定一致）。直角弯常在线还没爬到阵列物理边缘（pos 还小）就丢线，
 * 若不做处理舵机会卡在丢线前那个半截角度，弯根本转不过去——直接打满锁。 */
void Steering_lockMaxTurn(float direction)
{
    float steerRatio = (direction < 0.0f) ? -1.0f : 1.0f;
    Steering_setAngle(steerRatio);
}

/* 车辆当前实际曲率（1/cm，>0＝右转/右轮是内侧，<0＝左转/左轮是内侧，
 * 0＝直行）。算的是"当前平滑爬升到的脉宽"对应的曲率，不是 setAngle 刚
 * 算出来还没爬到的目标曲率——这样差速补偿才跟车轮实际转向进度同步，
 * 不会跑到舵机爬升前面去。 */
float Steering_getCurrentCurvature(void)
{
    float steerRatio = (gServoCurrentPulseUs < SERVO_PULSE_CENTER_US)
        ? -(float) (SERVO_PULSE_CENTER_US - gServoCurrentPulseUs) / (float) (SERVO_PULSE_CENTER_US - SERVO_PULSE_LEFT_US)
        :  (float) (gServoCurrentPulseUs - SERVO_PULSE_CENTER_US) / (float) (SERVO_PULSE_RIGHT_US - SERVO_PULSE_CENTER_US);

    float steerAngleRad = (steerRatio < 0.0f)
        ? steerRatio * gMaxSteerAngleLeftRad
        : steerRatio * gMaxSteerAngleRightRad;

    return tanf(steerAngleRad) / WHEELBASE_CM;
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
