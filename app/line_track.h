/**
 * @file    line_track.h
 * @brief   循迹控制模块 — PD 控制 (整数移位) + PWM 限幅
 *
 * ⚠️ 本模块的 PD 差速路径已废弃：主循环（main.c）的循迹差速已改由
 *    drive_control.c 的 DriveControl_tick() 处理（完整对齐 ackermann_car：
 *    二值查表 + ramp 平滑 + 内/外轮堵转补偿）。main.c 不再调用 line_track_run()。
 *    本文件保留是因为 line_track_get_debug() 仍被 uart_pid.c 的遥测帧调用，
 *    删除会导致链接错误。line_track_init() 仍被 main.c 调用（无害）。
 *
 * 基于 "最完美循迹" 的差速控制风格:
 *   传感器位置 ──→ P+D ──→ 差速量 ──→ 限幅 ──→ AT8236 电机 (-100~+100%)
 *
 * 速度域改为百分比 (-100~+100)，不再使用原始 PWM 值 (0~1000)。
 */

#ifndef __LINE_TRACK_H__
#define __LINE_TRACK_H__

#include "system.h"
#include "pid.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * 速度配置 — 百分比 (-100~+100)
 *
 * LINE_BASE_SPEED: 正常直行时的基础占空比%
 * LINE_MAX_SPEED:  转弯时外侧轮上限%
 * LINE_MIN_SPEED:  转弯时内侧轮下限% (0=自由滑行，负值=反转刹车)
 *
 * 丝滑调校：内轮下限给到 20%（不再断电滑行），弯道衔接无顿挫，
 * 内外轮速度差由 PD 平滑过渡，不会出现"咔"的断电感。
 *===========================================================================*/
#define LINE_BASE_SPEED         20          /* 基础速度 20%                                */
#define LINE_MAX_SPEED          50          /* 外轮上限 50%                                */
#define LINE_MIN_SPEED          0           /* 内轮下限 0%（给差速留空间，否则转弯不减内轮）*/

/*===========================================================================
 * PD 参数 (整数移位实现, 无浮点)
 *
 *   diff_p = (pos * KP_NUM) >> KP_SHIFT     →  P 项
 *   diff_d = (Δpos * KD_NUM) >> KD_SHIFT    →  D 项 (微分先行)
 *
 * 丝滑调校：
 *   Kp = 0.34 (3/8→略降)，P 响应柔和，不过度纠偏
 *   Kd = 0.5  (2/4)，D 项减半 —— D 大了对传感器噪声过敏、产生高频抖动，
 *           减半后抑制超调但仍保留阻尼，过弯更稳。
 *   差速量缩放更精细 (1/9)，量化误差更小、转向更线性。
 *===========================================================================*/
#define KP_NUM                  3           /* P 项分子 (Kp≈0.34)                          */
#define KP_SHIFT                3           /* P 项移位                                    */
#define KD_NUM                  2           /* D 项分子 (Kd=0.5)                           */
#define KD_SHIFT                2           /* D 项移位 (>>2 = /4)                          */

/* 差速量缩放：将 PD 输出的 diff（位置单位）缩放到百分比单位。
 * 丝滑调校：SCALE_SHIFT=3 不变（除以8），配合上面 D 项减半后的输出幅度，
 * 整体差速量更温和，转弯时内外轮速差更平缓。 */
#define DIFF_SCALE_NUM          1
#define DIFF_SCALE_SHIFT        3           /* diff_pct = diff_raw / 8                       */

/* 兼容旧接口 */
#define POS_KP_DEFAULT          0.34f
#define POS_KI_DEFAULT          0.0f
#define POS_KD_DEFAULT          0.5f
#define POS_OUT_LIMIT           30.0f       /* 百分比单位输出限幅                            */
#define POS_INT_LIMIT           30.0f

/*===========================================================================
 * 函数声明
 *===========================================================================*/

void line_track_get_debug(int16_t *p_term, int16_t *d_term,
                          int16_t *base, int16_t *diff, uint8_t *lost);

void line_track_init(void);
void line_track_set_base_speed(int16_t speed);
void line_track_set_pos_pid(float kp, float ki, float kd);

/**
 * @brief 执行一次循迹控制循环 (每 5ms 调用一次)
 *
 * 流程:
 *   1. 读取传感器位置
 *   2. 全白丢线 → 用上次位置 (无缝过渡)
 *   3. P 项 + D 项 (微分先行) 计算差速量
 *   4. 差速量缩放到百分比域
 *   5. 内轮减速、外轮保持基础速度
 *   6. PWM 限幅 [LINE_MIN_SPEED, LINE_MAX_SPEED]
 *   7. 输出到 AT8236 电机 (Motor_setSpeed)
 */
void line_track_run(void);

void line_track_stop(void);
void line_track_reset(void);

#endif /* __LINE_TRACK_H__ */
