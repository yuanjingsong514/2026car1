#include "telemetry.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

// 每 50ms 发送一帧 (TIM6 是 1ms，每 50 次发一次)
#define TELEMETRY_DIVIDER  50

static uint8_t s_tickCounter = 0;

void Telemetry_init(void)
{
    s_tickCounter = 0;
}

void Telemetry_send(int16_t leftTarget,  int16_t leftActual,  int16_t leftPWM,
                    int16_t rightTarget, int16_t rightActual, int16_t rightPWM,
                    uint8_t sensor)
{
    s_tickCounter++;
    if (s_tickCounter < TELEMETRY_DIVIDER) return;
    s_tickCounter = 0;

    // 帧格式: $PID,lt,la,lp,rt,ra,rp,se\r\n
    // 例: $PID,5,4,-2,5,6,3,0C
    char buf[64];
    int len = snprintf(buf, sizeof(buf),
                       "$PID,%d,%d,%d,%d,%d,%d,%02X\r\n",
                       leftTarget, leftActual, leftPWM,
                       rightTarget, rightActual, rightPWM,
                       sensor);

    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 10);
}
