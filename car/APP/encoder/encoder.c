#include "encoder.h"
#include "tim.h"  // 包含 STM32 定时器句柄 htim2 和 htim4

// 初始化编码器
void Encoder_init(void)
{
    // 启动 TIM2 (左轮) 和 TIM4 (右轮) 的硬件编码器模式
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    
    // 初始化计数器为 0
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
}

// 获取左编码器脉冲数 (读取后自动清零)
int16_t Encoder_getLeft(void)
{
    // 强制转换为 int16_t 自动处理正反转
    int16_t val = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    return val;
}

// 获取右编码器脉冲数 (读取后自动清零)
int16_t Encoder_getRight(void)
{
    int16_t val = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    
    // 注意：如果实际下地时，发现右轮前进脉冲是负的，可以直接改为 return -val;
    return -val;
}

// 将 10ms 周期的脉冲数转换为 RPM (转/分钟)
int16_t Encoder_pulsesToRPM(int16_t pulses)
{
    /* 
     * RPM 计算公式推导：
     * 1. 假设该函数每 10ms 调用一次，则 1 秒读取 100 次，1 分钟读取 6000 次。
     *    所以：1分钟总脉冲数 = pulses * 6000
     * 2. 因为 STM32 配置了 Encoder Mode TI1 and TI2，这是 4 倍频模式。
     *    所以：电机转一圈的实际硬件计数 = ENCODER_PPR_MOTOR * 4
     * 3. RPM = (pulses * 6000) / (ENCODER_PPR_MOTOR * 4)
     */
    return (int16_t)(((int32_t)pulses * 6000) / ((int32_t)ENCODER_PPR_MOTOR * 4));
}