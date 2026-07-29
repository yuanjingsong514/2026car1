/**
 * @file    steering.h
 * @brief   舵机转向控制接口
 */

#ifndef __STEERING_H__
#define __STEERING_H__

#include <stdint.h>

/* ============================ ================================
 * 转向控制模块（MG996R舵机，PWM_SERVO/TIMA1/PA28）
 * ============================================================
 * 脉宽标定值：
 *   最左 1150us · 中间 1500us · 最右 1800us
 *
 * 平滑运动：Steering_setAngle()/Steering_holdCenter() 只更新目标脉宽；
 * Steering_tick() 每次控制循环调用一次，朝目标走一步（STEERING_TICK_STEP_US）。
 * ============================================================ */

/* 启动舵机 PWM 定时器。必须在 SYSCFG_DL_init() 之后调用一次。 */
void Steering_init(void);

/* 设置目标转向角度。
 * steerRatio: -1.0（打满左）~ 0.0（直行）~ +1.0（打满右）
 * 不阻塞，立即返回。实际转动靠 Steering_tick() 逐步逼近。 */
void Steering_setAngle(float steerRatio);

/* 回中（steerRatio=0），不阻塞。 */
void Steering_holdCenter(void);

/* 丢线+转弯时用：直接打到满锁，方向由 direction 符号决定
 * （正=打右满锁，负=打左满锁，传 getCurrentCurvature() 的返回值即可）。 */
void Steering_lockMaxTurn(float direction);

/* 车辆当前实际曲率（1/cm，>0＝右转，<0＝左转，0＝直行）。算的是当前平滑
 * 爬升到的脉宽对应的曲率，给 drive_control.c 的差速补偿用。 */
float Steering_getCurrentCurvature(void);

/* 每次控制循环调用一次：把舵机实际脉宽朝目标脉宽走一步。 */
void Steering_tick(void);

#endif /* __STEERING_H__ */
