#ifndef __TRACKER_H
#define __TRACKER_H

#include "main.h"

// 速度参数（单位 RPM），根据实际情况调整
#define BASE_SPEED   5   // 直行基础速度
#define SLIGHT_DIFF   1   // 轻微偏离差速
#define HARD_DIFF     4   // 严重偏离差速

typedef enum {
    TRACK_FORWARD = 0,
    TRACK_LEFT_SLIGHT,
    TRACK_LEFT_HARD,
    TRACK_RIGHT_SLIGHT,
    TRACK_RIGHT_HARD,
    TRACK_STOP
} TrackCmd_t;

void       Tracker_init(void);
uint8_t    Tracker_read(void);
TrackCmd_t Tracker_getCmd(uint8_t sensorVal);
void       Tracker_applyCmd(TrackCmd_t cmd, int16_t *leftRPM, int16_t *rightRPM);

#endif /* __TRACKER_H */
