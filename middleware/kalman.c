/**
 * @file    kalman.c
 * @brief   一维卡尔曼滤波器实现 (详见 kalman.h 的状态方程说明)
 */

#include "kalman.h"

/*===========================================================================
 * 初始化
 *===========================================================================*/
void kalman1_init(kf1_t *kf, float q, float r)
{
    kf->q = q;
    kf->r = r;
    kf->x = 0.0f;    /* 初始估计 */
    kf->p = 1.0f;    /* 初始不确定度 (非0, 避免首帧增益为0) */
    /* 默认非自适应: r_min=r_max=r, update_adaptive 退化为固定 r */
    kf->r_min = r;
    kf->r_max = r;
    kf->innov = 0.0f;
}

/*===========================================================================
 * 递推一次 (预测 + 更新)
 *
 *   预测增益: p += q
 *   卡尔曼增益: k = p / (p + r)
 *   状态更新: x += k * (z - x)
 *   误差更新: p *= (1 - k)
 *===========================================================================*/
float kalman1_update(kf1_t *kf, float z)
{
    /* 预测: 不确定度增大 */
    kf->p += kf->q;

    /* 卡尔曼增益 (0~1, p 越大或 r 越小 → k 越大 → 越信任测量) */
    float k = kf->p / (kf->p + kf->r);

    /* 更新: 修正估计值, 缩减不确定度 */
    kf->x += k * (z - kf->x);
    kf->p *= (1.0f - k);

    return kf->x;
}

/*===========================================================================
 * 自适应模式: r 随新息大小动态调节
 *
 *   新息 e = z - x (测量与估计的差)。|e| 小→静止→用大 r 强滤波;
 *   |e| 大→正在变化→用小 r 弱滤波跟手。映射用洛伦兹形 (无 exp, 开销低):
 *     r = r_min + (r_max - r_min) * S² / (S² + e²)
 *   S = 过渡宽度, 控制"静止↔转动"切换的平滑程度。
 *===========================================================================*/
#define KF_ADAPT_SIGMA   5.0f    /* 过渡宽度 (LSB, 约 0.04°/s): 小于此值判为静止 */

void kalman1_init_adaptive(kf1_t *kf, float q, float r_min, float r_max)
{
    kalman1_init(kf, q, r_min);   /* 复用基础初始化 (x=0, p=1, r_min=r_max=r) */
    kf->r_min = r_min;
    kf->r_max = r_max;
}

float kalman1_update_adaptive(kf1_t *kf, float z)
{
    /* 1. 算新息, 按其大小自适应调节 r */
    float e = z - kf->x;
    float ae = (e < 0.0f) ? -e : e;          /* |e| */
    kf->innov = ae;                           /* 记录供调试 */
    float s2 = KF_ADAPT_SIGMA * KF_ADAPT_SIGMA;
    /* ae 小 → 因子趋 1 → r 趋 r_max (强滤); ae 大 → 因子趋 0 → r 趋 r_min (弱滤) */
    kf->r = kf->r_min + (kf->r_max - kf->r_min) * s2 / (s2 + ae * ae);

    /* 2. 标准卡尔曼递推 (用更新后的 r) */
    kf->p += kf->q;
    float k = kf->p / (kf->p + kf->r);
    kf->x += k * (z - kf->x);
    kf->p *= (1.0f - k);

    return kf->x;
}
