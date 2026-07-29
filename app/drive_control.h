#ifndef DRIVE_CONTROL_H
#define DRIVE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================
 * 电机驱动：开环分级表 + 转弯防堵转补偿（移植自 ackermann_car）
 * ============================================================
 * 主体是开环——根据灰度线偏移量决定用哪一档占空比（见 drive_control.c
 * 的 14 种情况分级表）。差速本身不依赖编码器，只在转弯时用编码器实测
 * 内/外轮有没有真的在转，做小范围防堵转补偿。
 *
 * 外侧轮：该转却不够快（堵转）→ PI 积分往同方向加码（compensateStallPct）
 * 内侧轮：不该转却在转（被拖着空转）→ 积分往负方向刹车（compensateInnerBrakePct）
 * 两个轮子用不同逻辑、各自独立积分状态，互不影响。
 *
 * 主循环周期 20ms（与 ackermann_car 一致），所有"每 tick 变化量"常量
 * 直接照搬，无需换算。
 * ============================================================ */

/* 主循环每次调用一次。positionValid/positionIndex 是这次（或丢线保持期间
 * 用上一次）灰度传感器算出来的位置（-5.5~+5.5，0=正中），用来判断查哪一
 * 档差速。motor1Delta/motor2Delta 是本 tick 编码器增量（电机1=右轮、电机2
 * =左轮），只给防堵转补偿用。内部直接调 Motor_setSpeed()，不阻塞。 */
void DriveControl_tick(bool positionValid, float positionIndex, int32_t motor1Delta, int32_t motor2Delta);

/* 停车：Motor_stop() + 清 ramp/积分状态。比 line_track_stop 多清了爬坡
 * 和补偿状态，避免下次启动时从错误起点开始爬。 */
void DriveControl_stop(void);

#endif /* DRIVE_CONTROL_H */
