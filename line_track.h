/**
 * @file    line_track.h
 * @brief   循迹控制模块 — PD 控制 (整数移位) + PWM 限幅 (恒定基础速度)
 *
 * 基于 "最完美循迹" (提交 562d679) 的恒定速度风格:
 *
 *   传感器位置 ──→ P+D ──→ 差速量 ──→ 限幅 ──→ 左右电机
 *                     ↑
 *                基础速度 200 (全程恒定, 不弯道降速)
 *
 *   全程基础速度恒定 200, 弯道靠 PD 差速 + PWM 限幅应对。
 */

#ifndef __LINE_TRACK_H__
#define __LINE_TRACK_H__

#include "system.h"
#include "pid.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * 速度配置 — 全程恒定 200 (最完美循迹基线)
 *===========================================================================*/
#define LINE_BASE_SPEED         200         /* 基础速度 (全程恒定)           */
#define LINE_MAX_SPEED          300         /* PWM 上限 (外轮加速极限)       */
#define LINE_MIN_SPEED          80          /* PWM 下限 (内轮减速极限)       */
#define PWM_RAMP_STEP           0           /* 0 = 关闭斜坡 (速度直接输出)    */

/*===========================================================================
 * PD 参数 (整数移位实现, 无浮点)
 *
 *   diff_p = (pos * KP_NUM) >> KP_SHIFT     →  P 项
 *   diff_d = (Δpos * KD_NUM) >> KD_SHIFT    →  D 项 (微分先行, 对位置微分)
 *
 *   ★ 2026-07-21 调参 (治左右小幅快抖):
 *     原 Kp=0.375 (3/8) 振荡, 减到 Kp=0.25 (2/8) 降增益压抖。
 *     Kd=1.0 不变 (阻尼)。
 *   调节指南:
 *   Kp 太小 → 转弯不够冲出;     Kp 太大 → 摇摆震荡
 *   Kd 太小 → 过弯甩尾/被动修正; Kd 太大 → 高频抖动
 *   还抖 → Kp 再减 (2/8→2/9) 或加位置低通滤波
 *===========================================================================*/
#define KP_NUM                  2           /* P 项分子 (原3, 减小治抖)        */
#define KP_SHIFT                3           /* P 项移位 (Kp=0.25, 原0.375)     */
#define KD_NUM                  2           /* D 项分子                        */
#define KD_SHIFT                1           /* D 项移位 (Kd=1.0)              */

/* 兼容旧接口 (line_track_set_pos_pid 仍可用, 但 PD 实际由上面的移位参数决定) */
#define POS_KP_DEFAULT          0.375f
#define POS_KI_DEFAULT          0.0f
#define POS_KD_DEFAULT          1.0f
#define POS_OUT_LIMIT           200.0f
#define POS_INT_LIMIT           200.0f

/*===========================================================================
 * 函数声明
 *===========================================================================*/

/**
 * @brief 获取 PD 调试信息 (供串口遥测)
 * @param p_term   [out] P 项贡献值
 * @param d_term   [out] D 项贡献值
 * @param base     [out] 当前基础速度 (恒定200)
 * @param diff     [out] PD 输出差速量
 * @param lost     [out] 是否丢线
 */
void line_track_get_debug(int16_t *p_term, int16_t *d_term,
                          int16_t *base, int16_t *diff, uint8_t *lost);

/**
 * @brief 初始化循迹控制器 (PD + PWM限幅, 恒定基础速度)
 */
void line_track_init(void);

/**
 * @brief 设置基础速度
 * @param speed 基础速度 (0~1000)
 */
void line_track_set_base_speed(int16_t speed);

/**
 * @brief 设置位置 PD 参数 (浮点接口, 内部忽略, 实际由移位宏决定)
 */
void line_track_set_pos_pid(float kp, float ki, float kd);

/**
 * @brief 执行一次循迹控制循环 (每 5ms 调用一次)
 *
 * 流程:
 *   1. 读取传感器位置
 *   2. 全白丢线 → 用上次位置 (无缝过渡)
 *   3. P 项 + D 项 (微分先行) 计算差速量
 *   4. PWM 限幅 [80, 300]
 *   5. 输出到电机
 */
void line_track_run(void);

/**
 * @brief 紧急停止
 */
void line_track_stop(void);

/**
 * @brief 重置控制器内部状态
 */
void line_track_reset(void);

#endif /* __LINE_TRACK_H__ */
