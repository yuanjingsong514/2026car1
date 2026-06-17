#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "main.h"

void Telemetry_init(void);
void Telemetry_send(int16_t leftTarget,  int16_t leftActual,  int16_t leftPWM,
                    int16_t rightTarget, int16_t rightActual, int16_t rightPWM,
                    uint8_t sensor);

#endif /* __TELEMETRY_H */
