#include "motor.h"
#include "tim.h"  // 包含定时器 htim3 句柄

// 实例化左右轮 PID
static PID_t s_pidLeft  = {PID_KP, PID_KI, PID_KD, 1.0, 0, 0, 0};
static PID_t s_pidRight = {PID_KP, PID_KI, PID_KD, 1.0, 0, 0, 0};

// 最近一次 PWM 输出值 (供遥测读取)
static int16_t s_lastLeftPWM  = 0;
static int16_t s_lastRightPWM = 0;

// 积分限幅 (防止积分饱和导致超调过大)
#define INTEGRAL_LIMIT  2000.0f

// 左电机 PWM 与方向控制
static void setLeftPWM(int16_t speed)
{
    // AIN1=SET, AIN2=RESET → 前进（已验证）
    if (speed > 0) {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
        speed = -speed;
    } else {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
    }

    if ((uint16_t)speed > PWM_MAX) speed = (int16_t)PWM_MAX;
    s_lastLeftPWM = speed;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)speed);
}

static void setRightPWM(int16_t speed)
{
    // BIN1=SET, BIN2=RESET → 前进（已验证）
    if (speed > 0) {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
        speed = -speed;
    } else {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
    }

    if ((uint16_t)speed > PWM_MAX) speed = (int16_t)PWM_MAX;
    s_lastRightPWM = speed;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)speed);
}

// 位置式 PID 算法实现
static int16_t pidCalc(PID_t *pid, int16_t measured)
{
    float error = (float)(pid->targetRPM - measured);
    
    // 累加积分
    pid->integral += error;
    
    // 积分抗饱和处理
    if (pid->integral >  INTEGRAL_LIMIT) pid->integral =  INTEGRAL_LIMIT;
    if (pid->integral < -INTEGRAL_LIMIT) pid->integral = -INTEGRAL_LIMIT;

    // 计算 PID 输出
    float output = pid->kp * error
                 + pid->ki * pid->integral
                 + pid->kd * (error - pid->lastError);
                 
    pid->lastError = error;

    // 将 PID 计算结果映射到 PWM 范围 (假设 300RPM 时达到 PWM_MAX)
    int16_t pwm = (int16_t)(output * (float)PWM_MAX / 300.0f);
    return pwm;
}

// 初始化电机
void Motor_init(void)
{
    // 启动 TIM3 的两路 PWM 输出
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    
    Motor_enable();
    setLeftPWM(0);
    setRightPWM(0);
}

// 设置目标转速
void Motor_setTargetLeft(int16_t rpm)  { s_pidLeft.targetRPM  = rpm; }
void Motor_setTargetRight(int16_t rpm) { s_pidRight.targetRPM = rpm; }

// 定时调用的 PID 更新函数 (应放入 10ms 的定时器中断中)
void Motor_pidUpdate(int16_t leftRPM, int16_t rightRPM)
{
    s_pidLeft.currentRPM  = leftRPM;
    s_pidRight.currentRPM = rightRPM;
    
    // 计算并下发 PWM
    setLeftPWM(pidCalc(&s_pidLeft,   leftRPM));
    setRightPWM(pidCalc(&s_pidRight, rightRPM));
}

void Motor_resetIntegral(void)
{
    s_pidLeft.integral  = 0;
    s_pidRight.integral = 0;
    s_pidLeft.lastError  = 0;
    s_pidRight.lastError = 0;
}

// 读取最近一次 PWM (供遥测)
int16_t Motor_getLeftPWM(void)   { return s_lastLeftPWM; }
int16_t Motor_getRightPWM(void)  { return s_lastRightPWM; }
int16_t Motor_getTargetLeft(void)  { return s_pidLeft.targetRPM; }
int16_t Motor_getTargetRight(void) { return s_pidRight.targetRPM; }

// 紧急停止并清空 PID 积分器
void Motor_stop(void)
{
    s_pidLeft.targetRPM  = 0;
    s_pidRight.targetRPM = 0;
    
    s_pidLeft.integral   = 0;
    s_pidRight.integral  = 0;
    
    setLeftPWM(0);
    setRightPWM(0);
}

// 使能 TB6612 (拉高 STBY)
void Motor_enable(void)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
}

// 禁用 TB6612 (拉低 STBY)
void Motor_disable(void)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
}