#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

// 请根据 MG513XP28 电机手册修改以下宏定义
// 例如：电机单圈脉冲数(13) * 减速比(30) = 390
#define ENCODER_PPR_MOTOR 390  

void Encoder_init(void);
int16_t Encoder_getLeft(void);
int16_t Encoder_getRight(void);
int16_t Encoder_pulsesToRPM(int16_t pulses);

#endif /* __ENCODER_H */