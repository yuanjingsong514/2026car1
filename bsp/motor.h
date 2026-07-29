/**
 * @file    motor.h
 * @brief   AT8236 双路电机驱动接口
 */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#include <stdint.h>

/* ============================================================
 * AT8236 电机驱动模块
 * ============================================================
 * SysConfig 外设分配：
 *   PWM_MOTOR1 (TIMG6): CC0=PA29(左电机正转/AIN1), CC1=PA30(左电机反转/AIN2)
 *   PWM_MOTOR2 (TIMG8): CC0=PA7(右电机正转/BIN1),   CC1=PB11(右电机反转/BIN2)
 *
 * AT8236 每个电机用两路 PWM 输入控制（"正反两路"），符号-幅值驱动：
 *   - 正转：正转通道给占空比，反转通道给 0
 *   - 反转：正转通道给 0，反转通道给占空比
 *   - 滑行：两路都给 0%
 *
 * 调用方只需传入 -100~100 的百分比，方向由 motor.c 内部处理。
 * ============================================================ */

/* 启动两路电机的 PWM 定时器。必须在 SYSCFG_DL_init() 之后调用。 */
void Motor_init(void);

/* 设置左右轮转速。
 * leftPct / rightPct 取值范围 [-100, 100]，单位 PWM 占空比百分比：
 *   - 正数 = 正转
 *   - 负数 = 反转
 *   - 0    = 停（滑行）
 * 超出 [-100, 100] 范围自动限幅。 */
void Motor_setSpeed(int16_t leftPct, int16_t rightPct);

/* 紧急停车：两路占空比清 0，滑行/自由停车。 */
void Motor_stop(void);

/* 刹车：先短时反转制动(消耗惯性)，再断电。
 * brakePct=反转制动占空比(正数, 内部取负), brakeMs=制动持续ms。
 * 阻塞实现——停车是瞬时事件, 卡几十ms无妨。减速箱自锁维持刹车后状态。 */
void Motor_brake(int16_t brakePct, uint16_t brakeMs);

#endif /* __MOTOR_H__ */
