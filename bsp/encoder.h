/**
 * @file    encoder.h
 * @brief   霍尔编码器 — 软件正交解码接口
 */

#ifndef __ENCODER_H__
#define __ENCODER_H__

#include <stdint.h>

/* ============================================================
 * 霍尔编码器模块（两个 MG520 电机各带霍尔编码器）
 * ============================================================
 * 引脚（SysConfig GPIO_ENCODERS）：
 *   电机1（右）：E1A=PB12, E1B=PA13
 *   电机2（左）：E2A=PB17, E2B=PB18
 * 全部使能双边沿中断 + 内部上拉，软件实现真正正交解码。
 *
 * 方向符号：电机1（右）镜像安装，与电机2（左）符号相反。
 *   ENCODER_MOTOR1_DIRECTION_SIGN = -1
 *   ENCODER_MOTOR2_DIRECTION_SIGN = +1
 * ============================================================ */

/* 使能编码器中断。必须在 SYSCFG_DL_init() 之后调用一次。 */
void Encoder_init(void);

/* 取出电机1（右路）自上次调用以来累计的脉冲增量（有符号），同时清零。 */
int32_t Encoder_getMotor1DeltaAndClear(void);

/* 电机2（左路），用法同上。 */
int32_t Encoder_getMotor2DeltaAndClear(void);

#endif /* __ENCODER_H__ */
