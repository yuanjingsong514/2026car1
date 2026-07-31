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

/* 直接设置目标脉宽（微秒），绕过角度接口。
 * 用于需要超出 ±1.0 角度范围的特殊点位（如急弯比打满再多打一点）。
 * pulseUs 取值范围建议 [900, 1900]，超出机械极限可能损坏舵机。 */
void Steering_setPulseUs(uint16_t pulseUs);

/* 每次控制循环调用一次：把舵机实际脉宽朝目标脉宽走一步。 */
void Steering_tick(void);

/* 读取当前目标脉宽(微秒) — 供 OLED 调试显示用。
 * 目标脉宽由 Steering_setPulseUs()/holdCenter() 设置, 是舵机要逼近的值;
 * 实际脉宽在 Steering_tick() 爬坡中可能滞后于目标。看目标能定位"猛打"。 */
uint16_t Steering_getTargetPulseUs(void);

#endif /* __STEERING_H__ */
