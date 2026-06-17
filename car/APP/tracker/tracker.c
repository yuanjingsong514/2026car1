#include "tracker.h"

/*
 * 传感器物理布局（从左到右面对小车前进方向）：
 *   L3   L2   L1   M0   R1   R2   R3
 *  bit6 bit5 bit4 bit3 bit2 bit1 bit0
 *
 * 硬件特性：检测到黑线 → 低电平（GPIO_PIN_RESET）→ 对应 bit 置 1
 *
 * 引脚映射（来自 main.h）：
 *   R3=PD0  R2=PD1  R1=PD4  M0=PD5  L1=PD6  L2=PD7  L3=PB4
 */

static uint8_t s_lastSensor = 0x08; // 默认中间压线（M0 = bit3）

void Tracker_init(void)
{
    s_lastSensor = 0x08;
}

uint8_t Tracker_read(void)
{
    uint8_t val = 0;

    // 黑线 = 低电平，检测到黑线时对应 bit 置 1
    if (HAL_GPIO_ReadPin(R3_GPIO_Port, R3_Pin) == GPIO_PIN_RESET) val |= (1u << 0);
    if (HAL_GPIO_ReadPin(R2_GPIO_Port, R2_Pin) == GPIO_PIN_RESET) val |= (1u << 1);
    if (HAL_GPIO_ReadPin(R1_GPIO_Port, R1_Pin) == GPIO_PIN_RESET) val |= (1u << 2);
    if (HAL_GPIO_ReadPin(M0_GPIO_Port, M0_Pin) == GPIO_PIN_RESET) val |= (1u << 3);
    if (HAL_GPIO_ReadPin(L1_GPIO_Port, L1_Pin) == GPIO_PIN_RESET) val |= (1u << 4);
    if (HAL_GPIO_ReadPin(L2_GPIO_Port, L2_Pin) == GPIO_PIN_RESET) val |= (1u << 5);
    if (HAL_GPIO_ReadPin(L3_GPIO_Port, L3_Pin) == GPIO_PIN_RESET) val |= (1u << 6);

    return val;
}

TrackCmd_t Tracker_getCmd(uint8_t sensorVal)
{
    // 全黑（7路全压）：停止线或十字路口
    if (sensorVal == 0x7F) return TRACK_STOP;

    // 全白（丢线）：用上次有效状态继续转向找线
    if (sensorVal == 0x00) sensorVal = s_lastSensor;

    // 记录本次有效状态
    s_lastSensor = sensorVal;

    /*
     * 加权求和：
     *   bit0(R3)=+3  bit1(R2)=+2  bit2(R1)=+1
     *   bit3(M0)= 0
     *   bit4(L1)=-1  bit5(L2)=-2  bit6(L3)=-3
     *
     * 结果为正 → 黑线偏右 → 需要右转
     * 结果为负 → 黑线偏左 → 需要左转
     */
    static const int8_t weight[7] = {3, 2, 1, 0, -1, -2, -3};
    int16_t sum = 0;
    for (int i = 0; i < 7; i++) {
        if (sensorVal & (1u << i)) sum += weight[i];
    }

    if      (sum >= 3)  return TRACK_RIGHT_HARD;
    else if (sum == 2)  return TRACK_RIGHT_SLIGHT;
    else if (sum >= -1) return TRACK_FORWARD;       // -1、0、1 都算直行
    else if (sum >= -3) return TRACK_LEFT_SLIGHT;
    else                return TRACK_LEFT_HARD;
}

void Tracker_applyCmd(TrackCmd_t cmd, int16_t *leftRPM, int16_t *rightRPM)
{
    switch (cmd) {
        case TRACK_FORWARD:
            *leftRPM  = BASE_SPEED;
            *rightRPM = BASE_SPEED;
            break;
        case TRACK_RIGHT_SLIGHT:
            // 黑线偏右，右转：左轮加速，右轮减速
            *leftRPM  = BASE_SPEED + SLIGHT_DIFF;
            *rightRPM = BASE_SPEED - SLIGHT_DIFF;
            break;
        case TRACK_RIGHT_HARD:
            *leftRPM  = BASE_SPEED + HARD_DIFF;
            *rightRPM = BASE_SPEED - HARD_DIFF;
            break;
        case TRACK_LEFT_SLIGHT:
            // 黑线偏左，左转：右轮加速，左轮减速
            *leftRPM  = BASE_SPEED - SLIGHT_DIFF;
            *rightRPM = BASE_SPEED + SLIGHT_DIFF;
            break;
        case TRACK_LEFT_HARD:
            *leftRPM  = BASE_SPEED - HARD_DIFF;
            *rightRPM = BASE_SPEED + HARD_DIFF;
            break;
        case TRACK_STOP:
        default:
            *leftRPM  = 0;
            *rightRPM = 0;
            break;
    }
}
