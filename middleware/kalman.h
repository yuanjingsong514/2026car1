/**
 * @file    kalman.h
 * @brief   一维卡尔曼滤波器 — 用于平滑陀螺角速度等带噪测量
 *
 * 状态方程 (一维, 常量模型 — 假设真实值短时间内近似不变):
 *   x[k] = x[k-1]            (预测: 沿用上一次估计)
 *   z[k] = x[k] + v[k]       (测量 = 真值 + 测量噪声)
 *
 * 递推 (标准卡尔曼 5 式的一维简化):
 *   预测: p = p + q          (q = 过程噪声方差, 越大越信任测量)
 *   增益: k = p / (p + r)    (r = 测量噪声方差, 越大越信任估计)
 *   更新: x = x + k * (z - x)
 *         p = (1 - k) * p
 *
 * 调参:
 *   q 大 / r 小 → 信任测量, 响应快, 滤波弱 (数值跳动)
 *   q 小 / r 大 → 信任估计, 滤波强, 有滞后 (平滑但迟钝)
 *   典型起点: q=0.01~1, r=0.1~10, 视传感器噪声大小调
 *
 * 用法:
 *   kf1_t kf;
 *   kalman1_init(&kf, 0.5f, 2.0f);        // q, r
 *   float smooth = kalman1_update(&kf, raw_value);
 */

#ifndef __KALMAN_H__
#define __KALMAN_H__

#include <stdint.h>

/*===========================================================================
 * 一维卡尔曼状态
 *===========================================================================*/
typedef struct {
    float q;       /* 过程噪声方差 (≥0)            */
    float r;       /* 测量噪声方差 (≥0, 自适应时为当前值) */
    float x;       /* 当前状态估计 (滤波输出)      */
    float p;       /* 估计误差方差 (不确定度)      */
    /* 自适应参数 (仅 kalman1_update_adaptive 使用) */
    float r_min;   /* 强滤波下限 (新息大/转动时, 弱滤波跟手) */
    float r_max;   /* 弱滤波上限 (新息小/静止时, 强滤波压噪) */
    float innov;   /* 上次新息 z-x (绝对值), 供调试 */
} kf1_t;

/*===========================================================================
 * 函数声明
 *===========================================================================*/

/**
 * @brief 初始化一维卡尔曼滤波器
 * @param kf   滤波器状态
 * @param q    过程噪声方差 (越大越信任新测量)
 * @param r    测量噪声方差 (越大越信任旧估计)
 *
 * 初始估计 x=0, 初始不确定度 p=1 (中性起点)。
 */
void kalman1_init(kf1_t *kf, float q, float r);

/**
 * @brief 输入新测量值, 返回滤波后的估计
 * @param kf  滤波器状态
 * @param z   新测量值
 * @return    滤波后的估计 (同时更新 kf->x)
 *
 * ★ 必须以固定节拍调用 (如每 5ms), q/r 的效果与节拍相关。
 */
float kalman1_update(kf1_t *kf, float z);

/**
 * @brief 初始化自适应模式: r 随新息 |z-x| 在 [r_min, r_max] 间动态调节
 * @param r_min  转动时 (新息大) 的 r, 小→弱滤波→跟手不滞后
 * @param r_max  静止时 (新息小) 的 r, 大→强滤波→压噪声
 *
 * 效果: 静止时强滤波压抖, 转动时弱滤波跟随, 一套参数兼顾两场景。
 * 典型: q=0.5, r_min=0.5, r_max=20 (静止 r_max 比固定 r=2 强 10 倍)。
 */
void kalman1_init_adaptive(kf1_t *kf, float q, float r_min, float r_max);

/**
 * @brief 自适应更新: 按新息大小动态调 r, 再做标准卡尔曼递推
 *
 *   新息小 (静止) → r 趋向 r_max → 增益 k 小 → 强滤波
 *   新息大 (转动) → r 趋向 r_min → 增益 k 大 → 弱滤波跟手
 */
float kalman1_update_adaptive(kf1_t *kf, float z);

/**
 * @brief 取当前估计 (不更新)
 */
static inline float kalman1_get(const kf1_t *kf)
{
    return kf->x;
}

#endif /* __KALMAN_H__ */
