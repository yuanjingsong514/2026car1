#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

// 假设定时器 ARR 值为 1000
#define PWM_MAX 1000 

// 默认的 PID 参数 (需要根据小车实际情况整定)
#define PID_KP  2.0f
#define PID_KI  0.5f
#define PID_KD  0.1f

// PID 结构体定义
typedef struct {
    float kp;
    float ki;
    float kd;
    int16_t targetRPM;   // 目标速度 (RPM)
    int16_t currentRPM;  // 当前速度 (RPM)
    float integral;      // 误差积分
    float lastError;     // 上次误差
} PID_t;

// 函数声明
void Motor_init(void);
void Motor_setTargetLeft(int16_t rpm);
void Motor_setTargetRight(int16_t rpm);
void Motor_pidUpdate(int16_t leftRPM, int16_t rightRPM);
void Motor_resetIntegral(void);
int16_t Motor_getLeftPWM(void);
int16_t Motor_getRightPWM(void);
int16_t Motor_getTargetLeft(void);
int16_t Motor_getTargetRight(void);
void Motor_stop(void);
void Motor_enable(void);
void Motor_disable(void);

#endif /* __MOTOR_H */