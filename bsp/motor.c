/**
 * @file    motor.c
 * @brief   AT8236 双路电机驱动 — 符号-幅值 (sign-magnitude) PWM
 *
 * ★ 左右映射已由逐路实测确认（与 ackermann_car 参考工程一致）：
 *   PWM_MOTOR1 (TIMG6): CC0=PA29, CC1=PA30  →  实际接【右电机】
 *   PWM_MOTOR2 (TIMG8): CC0=PA7,  CC1=PB11  →  实际接【左电机】
 * 注意：和 SysConfig 实例名暗示的"MOTOR1=左"相反，以本注释为准。
 *
 * ★ 方向：右电机镜像安装，正向输入时物理向后，需取反；左电机方向正常。
 *   （逐路测试：给 MOTOR1 正值 → 右轮向后；给 MOTOR2 正值 → 左轮向前）
 *
 * PWM 周期=1000, Edge-aligned Up Counting, BUSCLK=32MHz → 32kHz PWM
 *
 * AT8236 每路电机用两路 PWM 输入控制（"正反两路"）：
 *   - 正转：正转通道给占空比，反转通道给 0
 *   - 反转：正转通道给 0，反转通道给占空比
 *   - 滑行：两路都给 0%
 */

#include "motor.h"
#include "ti_msp_dl_config.h"

/* PWM 周期 — 对应 SysConfig 里 PWM_MOTOR1/PWM_MOTOR2 的 timerCount (999+1=1000) */
#define PWM_PERIOD 1000u

/* 把百分比限制在 [-100, 100] 区间 */
static int16_t clampPct(int16_t pct)
{
    if (pct > 100) return 100;
    if (pct < -100) return -100;
    return pct;
}

/* 刹车标志值：Motor_setSpeed 传入此值代表该轮"主动刹车"（不是滑行）。
 * 利用 [-100,100] 之外的特殊值做约定，clampPct 之前拦截。 */
#define MOTOR_BRAKE_PCT         999

/* 按"符号-幅值"方式驱动一个电机的两路 PWM 通道：
 *   pct >= 0：正转通道（fwdIdx）给占空比，反转通道（revIdx）给 0
 *   pct <  0：反转通道给占空比，正转通道给 0
 *   pct == MOTOR_BRAKE_PCT：两路都给满 → AT8236 的 IN1=1,IN2=1 电机短接，
 *                            主动刹车（锁死），区别于两路都 0 的"滑行"。
 * (PWM_PERIOD - 1) 而不是 PWM_PERIOD 做分母上限：定时器向下/向上计数边界处理 */
static void setChannelPct(GPTIMER_Regs *inst, DL_TIMER_CC_INDEX fwdIdx,
    DL_TIMER_CC_INDEX revIdx, int16_t pct)
{
    if (pct == MOTOR_BRAKE_PCT) {
        /* 主动刹车：两路 PWM 都给满占空比，电机两端短接产生反电动势阻力 */
        DL_Timer_setCaptureCompareValue(inst, PWM_PERIOD - 1u, fwdIdx);
        DL_Timer_setCaptureCompareValue(inst, PWM_PERIOD - 1u, revIdx);
        return;
    }

    pct = clampPct(pct);

    uint32_t duty = ((pct < 0) ? (uint32_t)(-pct) : (uint32_t)pct) * (PWM_PERIOD - 1u) / 100u;

    if (pct >= 0) {
        DL_Timer_setCaptureCompareValue(inst, duty, fwdIdx);
        DL_Timer_setCaptureCompareValue(inst, 0, revIdx);
    } else {
        DL_Timer_setCaptureCompareValue(inst, 0, fwdIdx);
        DL_Timer_setCaptureCompareValue(inst, duty, revIdx);
    }
}

void Motor_init(void)
{
    /* PWM_MOTOR1=TIMG6, PWM_MOTOR2=TIMG7 — 两个都是 TIMG 外设 */
    DL_TimerG_startCounter(PWM_MOTOR1_INST);
    DL_TimerG_startCounter(PWM_MOTOR2_INST);
}

void Motor_setSpeed(int16_t leftPct, int16_t rightPct)
{
    /* 实测路由（与 ackermann_car 一致）：MOTOR1=右轮，MOTOR2=左轮。
     * 右轮镜像安装 → 取反，使 leftPct/rightPct>0 时两轮都物理向前。 */
    setChannelPct(PWM_MOTOR1_INST, DL_TIMER_CC_0_INDEX, DL_TIMER_CC_1_INDEX, -rightPct);
    setChannelPct(PWM_MOTOR2_INST, DL_TIMER_CC_0_INDEX, DL_TIMER_CC_1_INDEX, leftPct);
}

void Motor_stop(void)
{
    Motor_setSpeed(0, 0);
}
