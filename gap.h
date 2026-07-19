/**
 * @file    gap.h
 * @brief   空白区域 (gap) 过渡状态机 — 黑线循迹 + MPU6050 航向保持
 *
 * 架构:
 *
 *   ┌─────────────────────────────────────────────────────────┐
 *   │                     gap_run() (每5ms)                    │
 *   │                                                         │
 *   │   传感器全白 → 进 GAP (锁定 Yaw 基准, 查配置表)          │
 *   │                                                         │
 *   │   ┌── GAP_TRACK ──┐   全白≥ENTER_FRAMES   ┌─ GAP_STRAIGHT─┐
 *   │   │ line_track_run│ ─────────────────────→│ Yaw PD 保持   │
 *   │   │ (循迹主导)    │                       │ 锁定航向直行  │
 *   │   └───────────────┘ ←─────────────────────└───────────────┘
 *   │           ↑                                     │
 *   │           │     见黑线 (black_cnt≥EXIT)         ├─ 若配置为转弯 ──→
 *   │           └─────────────────────────────────────┘    GAP_TURN
 *   │                                                         │
 *   │   GAP_TURN: Yaw PD 转到 (locked + turn_delta)          │
 *   └─────────────────────────────────────────────────────────┘
 *
 *   ★ 同一时刻只有一个模块写 motor_set_both:
 *     GAP_TRACK 态由 line_track_run() 写;
 *     GAP_STRAIGHT / GAP_TURN 态由 gap_run() 写 (此时不调 line_track_run)。
 *
 * Yaw 单位: centidegree (1° = 100), 见 mpu6050.h
 */

#ifndef __GAP_H__
#define __GAP_H__

#include "system.h"
#include <stdint.h>

/*===========================================================================
 * 状态枚举
 *===========================================================================*/
typedef enum {
    GAP_TRACK    = 0,   /* 正常循迹, line_track 主导                       */
    GAP_STRAIGHT = 1,   /* 直行 gap: Yaw PD 保持锁定航向                   */
    GAP_TURN     = 2    /* 转弯 gap: Yaw PD 转到 locked + turn_delta       */
} gap_state_t;

/*===========================================================================
 * 跑道模式
 *   GAP_MODE_OVAL : 椭圆 (1 圆弧 + 1 gap/圈, gap 直行)
 *   GAP_MODE_FIG8 : 八字 (2 圆弧 + 2 gap/圈, gap 直行)
 *===========================================================================*/
typedef enum {
    GAP_MODE_OVAL = 0,
    GAP_MODE_FIG8 = 1,
} gap_mode_t;

/*===========================================================================
 * Gap 触发/退出阈值
 *
 *   进 gap: 连续 GAP_ENTER_FRAMES 帧全白才确认 (15ms, 防跨线瞬时全白)
 *   出 gap: GAP_EXIT_BLACKS 路黑线, 持续 GAP_EXIT_FRAMES 帧确认 (30ms)
 *===========================================================================*/
#define GAP_ENTER_FRAMES        3       /* 全白确认 (15ms = 3×5ms)          */
#define GAP_EXIT_BLACKS         1       /* 重捕阈值: 1 路见黑               */
#define GAP_EXIT_FRAMES         6       /* 重捕确认 (30ms = 6×5ms)          */

/*===========================================================================
 * Yaw PD 参数 (整数移位, 对齐 line_track 风格)
 *
 *   diff_p = (err  * YKP_NUM) >> YKP_SHIFT    → Kp = 1/32 = 0.03125
 *   diff_d = (derr * YKD_NUM) >> YKD_SHIFT    → Kd = 1/2  = 0.5
 *
 *   err 单位 centidegree, diff 单位 PWM。
 *   调节: 不回正→增大Kp; 震荡→减小Kp/增大Kd; 高频抖动→减小Kd
 *
 *   ★ Yaw 死区 (YAW_DEADBAND, 2026-07-19): |err| < 死区时不修正,
 *     避免陀螺噪声(几个 LSB)导致 gap 内左右微颤。
 *     50 centidegree = 0.5°, 小于此偏差视为噪声。
 *===========================================================================*/
#define YKP_NUM                 1
#define YKP_SHIFT               5       /* Kp = 0.03125 (原 0.0625, 降敏感)*/
#define YKD_NUM                 1
#define YKD_SHIFT               1       /* Kd = 0.5                        */

#define YAW_DEADBAND            50      /* yaw 死区 (centidegree, 0.5°)     */

#define GAP_DIFF_MAX            80      /* 差速限幅, 防过冲打滑 (调试期保守) */
#define GAP_DEFAULT_SPEED       150     /* gap 默认速度 (调试期保守, 防转圈打坏) */

/*===========================================================================
 * Gap 安全看门狗 (防 Yaw 失效导致跑飞)
 *   GAP 期间帧数累计, 超过上限强制停车 (退出仍按黑线, 看门狗只兜底防失控)
 *===========================================================================*/
#define GAP_WATCHDOG_FRAMES     400     /* 400×5ms = 2s                     */

/*===========================================================================
 * Gap 配置表条目
 *===========================================================================*/
typedef enum {
    GAP_TYPE_STRAIGHT = 0,   /* 直行 gap: 保持锁定航向                   */
    GAP_TYPE_TURN     = 1    /* 转弯 gap: 转 turn_delta_cd 角度         */
} gap_type_t;

typedef struct {
    gap_type_t type;
    int32_t    turn_delta_cd;   /* °×100, 仅 TURN 用; 正/负由标定定      */
    int16_t    speed;           /* 该 gap 速度 (0=用 GAP_DEFAULT_SPEED)  */
} gap_cfg_t;

/*===========================================================================
 * API
 *===========================================================================*/

/* 初始化状态机 (默认 GAP_MODE_OVAL) */
void gap_init(void);

/* 设置跑道模式 (MENU 阶段选模式后调; 会复位 gap 表索引到 0) */
void gap_set_mode(gap_mode_t mode);

/* 读取当前模式 */
gap_mode_t gap_get_mode(void);

/* 每 5ms 调用: 分发控制 (TRACK→line_track, GAP→Yaw PD) */
void gap_run(void);

/* 停车 + 复位到 TRACK */
void gap_stop(void);

/* 遥测 (main.c 读)
 *   yaw/target/diff: 当前 yaw / 目标 yaw / PD 差速
 *   state: GAP_TRACK/STRAIGHT/TURN
 *   lost_cnt: 进 gap 全白帧计数
 *   gap_index: 当前 gap 编号 (0/1..., 用于显示 GAP0/GAP1) */
void gap_get_debug(int32_t *yaw, int32_t *target,
                   int16_t *diff, uint8_t *state, uint8_t *lost_cnt,
                   uint8_t *gap_index);

#endif /* __GAP_H__ */
