#include "drive_control.h"
#include "motor.h"
#include "steering.h"

/* ============================================================
 * 移植自 ackermann_car/drive_control.c，适配 2024car 的模块划分：
 *   - 删掉 #include "grayscale_sensor.h"（2024car 用 sensor.c，接口不同）
 *   - SENSOR_PITCH_CM / GRAYSCALE_MAX_ABS_POSITION / GRAYSCALE_MIDDLE_ZONE_
 *     MAX_ABS_POSITION 这三个宏在 ackermann 定义在 grayscale_sensor.h，
 *     2024car 没有该头文件，这里就地定义。
 * 逻辑、常量数值全部原样照搬。主循环 20ms 与 ackermann 同周期，零换算。
 * ============================================================ */

/* 探头间距（实测 1cm）—— ackermann 定义在 grayscale_sensor.h，这里就地定义 */
#define SENSOR_PITCH_CM 1.0f

/* 阵列几何上能算出来的最大 |position_index|，(12-1)/2 */
#define GRAYSCALE_MAX_ABS_POSITION 5.5f

/* 中间 2 路（探头 index 5~6）对应 -0.5~+0.5，超出即外侧转向区 */
#define GRAYSCALE_MIDDLE_ZONE_MAX_ABS_POSITION 0.5f

/* 开环固定占空比——正常寻线最大 60%，转弯外轮 55%（实车要求降速过弯，
 * 原 ackermann 是 70%，为转弯更稳/给舵机更多转位时间降低，50→55 微调）。 */
#define DRIVE_BASE_SPEED_PCT 60

/* 占空比硬上限分两档：正常寻线 ceiling=60，转弯 ceiling=100（留 headroom
 * 给堵转补偿）。 */
#define NORMAL_MAX_DRIVE_PCT 60.0f
#define MAX_DRIVE_PCT 100.0f

/* ============================================================
 * 14 种巡线情况分级表——"不转弯/转弯"两级二值设计
 * ============================================================
 * 情况1~12：|positionIndex| 的 12 个量化台阶（0、0.5、1.0、...、5.5）
 * 情况13：丢线 + 丢线前直行（数组下标 12）
 * 情况14：丢线 + 丢线前转弯（数组下标 13）
 *
 * isTurning 为真（情况3~12、14）：outerPct=55，innerPct=0
 * isTurning 为假（情况1~2、13）：outerPct=innerPct=NORMAL_MAX_DRIVE_PCT(40)
 * ============================================================ */
#define SITUATION_COUNT 14
#define SITUATION_LOST_STRAIGHT 12
#define SITUATION_LOST_TURN     13

static const float kSituationOuterPct[SITUATION_COUNT] = {
    /*  0 (|pos|=0.0，不转弯） */ 60.0f,
    /*  1 (|pos|=0.5，不转弯） */ 60.0f,
    /*  2 (|pos|=1.0，转弯）   */ 55.0f,
    /*  3 (|pos|=1.5，转弯）   */ 55.0f,
    /*  4 (|pos|=2.0，转弯）   */ 55.0f,
    /*  5 (|pos|=2.5，转弯）   */ 55.0f,
    /*  6 (|pos|=3.0，转弯）   */ 55.0f,
    /*  7 (|pos|=3.5，转弯）   */ 55.0f,
    /*  8 (|pos|=4.0，转弯）   */ 55.0f,
    /*  9 (|pos|=4.5，转弯）   */ 55.0f,
    /* 10 (|pos|=5.0，转弯）   */ 55.0f,
    /* 11 (|pos|=5.5，转弯）   */ 55.0f,
    /* 12 丢线+直行（不转弯）   */ 60.0f,
    /* 13 丢线+转弯             */ 55.0f,
};
static const float kSituationInnerPct[SITUATION_COUNT] = {
    /*  0 (|pos|=0.0，不转弯） */ 60.0f,
    /*  1 (|pos|=0.5，不转弯） */ 60.0f,
    /*  2 (|pos|=1.0，转弯）   */ 0.0f,
    /*  3 (|pos|=1.5，转弯）   */ 0.0f,
    /*  4 (|pos|=2.0，转弯）   */ 0.0f,
    /*  5 (|pos|=2.5，转弯）   */ 0.0f,
    /*  6 (|pos|=3.0，转弯）   */ 0.0f,
    /*  7 (|pos|=3.5，转弯）   */ 0.0f,
    /*  8 (|pos|=4.0，转弯）   */ 0.0f,
    /*  9 (|pos|=4.5，转弯）   */ 0.0f,
    /* 10 (|pos|=5.0，转弯）   */ 0.0f,
    /* 11 (|pos|=5.5，转弯）   */ 0.0f,
    /* 12 丢线+直行（不转弯）   */ 60.0f,
    /* 13 丢线+转弯             */ 0.0f,
};

/* D 项：横向偏移变化快时给内侧轮额外降速。量化噪声门限 = 0.5 个探头间距。 */
#define CENTER_D_TERM_PCT_PER_CM 3.0f
#define CENTER_DERIVATIVE_NOISE_THRESHOLD_CM (0.5f * SENSOR_PITCH_CM)

/* 电机占空比线性加减速：升速 15、降速 60，每个 20ms tick。
 * 升速可以慢，转弯后降速要快（不对称原则）。 */
#define MOTOR_PWM_RAMP_UP_STEP_PCT   15
#define MOTOR_PWM_RAMP_DOWN_STEP_PCT 60

/* ============================================================
 * 转弯防堵转补偿
 * ============================================================ */
/* 编码器增量绝对值不超过这个数就判定"这一 tick 没有真的在转" */
#define STALL_PULSE_THRESHOLD 2

#define STALL_INTEGRAL_STEP_PCT  4.0f  /* 积分每 tick 爬升多少 */
#define STALL_INTEGRAL_DECAY_PCT 6.0f  /* 状态正常后每 tick 退多少 */

/* 外轮补偿积分封顶。原 ackermann 是 70 巡航 + 30 补偿 = 100 = MAX_DRIVE_PCT；
 * 外轮巡航降到 55 后，55+30=85 < 100，封顶不到 100，反而更保守（堵转补偿
 * 最多把外轮顶到 85%）。这个值不变——降速过弯后外轮不太需要那么强的
 * 堵转补偿，85% 够用。若实车转弯外轮还是堵转，可调高到 35（顶到 90%）。 */
#define OUTER_STALL_INTEGRAL_MAX_PCT 30.0f

/* 内轮刹车力度上限（含 D 项叠加后的总量）。
 * 实车反馈"内轮刹不够"→ 30→50，刹得更狠（最多反转 50% 制动）。
 * 注意：STEP_PCT(4) 不变，爬满时间相应变长（50/4≈12.5 tick≈250ms）。 */
#define INNER_BRAKE_MAX_PCT 50.0f

/* ============================================================
 * 左右轮速度补偿（trim）——治左右轮机械不对称（直线跑偏 + 逆顺时针差异）
 * ============================================================
 * 软件层左右完全镜像对称（见 DriveControl_tick 的 leftIsOuter 分支），所以
 * 顺逆时针表现不同，根因在物理层：左右电机/轮子同样占空比下实际转速不
 * 一致。trim 给左右轮各自一个独立占空比偏置，手动抵消这个差异。
 *
 * 全段生效（直线 + 转弯都在最终输出上叠加），见 DriveControl_tick 末尾。
 *
 * ★ 实车诊断结论：右轮比左轮强（逆时针外轮=右轮，速度明显比顺时针外轮
 *   =左轮大）。所以 RIGHT_TRIM 给负值削弱右轮：
 *   - 逆时针（右轮外）：右轮降速 → 差速不过激 → 不冲出
 *   - 顺时针（右轮内）：右轮降速 → 刹得更狠（有利，顺时针本就正常）
 *   - 直线：右轮降速 → 抵消右轮强 → 走直
 *
 * 调节：从 RIGHT_TRIM_PCT=-5 试起，看逆时针表现。
 *   - 逆时针还冲出/右轮还快 → 加大负值（-8、-10）
 *   - 逆时针转不过去了（矫枉过正）→ 回调（-3）
 *   - 顺时针变差 → 说明右轮削弱过头，回调
 * ============================================================ */
#define LEFT_TRIM_PCT  0.0f    /* 左轮占空比偏置，正值=左轮加速 */
#define RIGHT_TRIM_PCT -8.0f   /* 右轮占空比偏置，负值=右轮减速（右轮电机较强，削弱它对齐左轮）★ 实车调。-5→-8 加大补偿，逆时针右轮还太快/冲出 */

/* 内轮、外轮各自独立的积分状态，只在转弯期间更新/消费，不转弯时清零。 */
static float gInnerBrakeIntegral = 0.0f;
static float gOuterStallIntegral = 0.0f;

/* D 项状态：上一次有效读数的横向偏移（cm） */
static float gLastDeltaXCm = 0.0f;

/* 诊断变量（非 static，供 main.c 遥测读取当前实际下发占空比） */
int16_t gLeftTargetPct = 0;
int16_t gRightTargetPct = 0;
int16_t gLeftCurrentPct = 0;
int16_t gRightCurrentPct = 0;

static int16_t clampPct(float pct)
{
    if (pct > 100.0f) return 100;
    if (pct < -100.0f) return -100;
    return (int16_t) pct;
}

/* 外轮 PI 闭环防堵转补偿：该转却不够快（堵转）→ 积分加码同方向。
 * 这一份逻辑在 2024car 里只剩外轮用（内轮用下面专门的刹车逻辑）。 */
static float compensateStallPct(float pct, int32_t delta, float *integral, float ceilingPct, float integralMaxPct)
{
    int32_t absDelta = (delta < 0) ? -delta : delta;

    if (pct != 0.0f && absDelta <= STALL_PULSE_THRESHOLD) {
        /* 目标非零但编码器几乎没增量——堵转，加大补偿 */
        *integral += STALL_INTEGRAL_STEP_PCT;
        if (*integral > integralMaxPct) {
            *integral = integralMaxPct;
        }
    } else {
        /* 确认在转（或目标本来就是 0），补偿退回去 */
        *integral -= STALL_INTEGRAL_DECAY_PCT;
        if (*integral < 0.0f) {
            *integral = 0.0f;
        }
    }

    float compensated;
    if (pct < 0.0f) {
        /* 反转：补偿往更负方向顶 */
        compensated = pct - *integral;
        if (compensated < -ceilingPct) {
            compensated = -ceilingPct;
        }
    } else {
        compensated = pct + *integral;
        if (compensated > ceilingPct) {
            compensated = ceilingPct;
        }
    }
    return compensated;
}

/* 内轮"锁 0%"专属刹车逻辑：目标是 0（不该转），编码器显示在转 → 往负方向刹。
 * 触发条件、修正方向都跟 compensateStallPct 相反，所以单独写。 */
static float compensateInnerBrakePct(float pct, int32_t delta, float *brakeIntegral)
{
    int32_t absDelta = (delta < 0) ? -delta : delta;

    if (absDelta > STALL_PULSE_THRESHOLD) {
        /* 目标 0 但确实有明显转动——不该转却在转，加大刹车 */
        *brakeIntegral += STALL_INTEGRAL_STEP_PCT;
        if (*brakeIntegral > INNER_BRAKE_MAX_PCT) {
            *brakeIntegral = INNER_BRAKE_MAX_PCT;
        }
    } else {
        /* 没有明显转动，确认刹住了，刹车力度退回去 */
        *brakeIntegral -= STALL_INTEGRAL_DECAY_PCT;
        if (*brakeIntegral < 0.0f) {
            *brakeIntegral = 0.0f;
        }
    }

    float compensated = pct - *brakeIntegral;
    if (compensated < -INNER_BRAKE_MAX_PCT) {
        compensated = -INNER_BRAKE_MAX_PCT;
    }
    return compensated;
}

/* 升速用 rampUpStep，降速用 rampDownStep——两个方向独立 */
static int16_t rampToward(int16_t current, int16_t target, int16_t rampUpStep, int16_t rampDownStep)
{
    int16_t diff = target - current;
    if (diff > 0) {
        return (diff > rampUpStep) ? (int16_t) (current + rampUpStep) : target;
    }
    if (diff < 0) {
        return (diff < -rampDownStep) ? (int16_t) (current - rampDownStep) : target;
    }
    return target;
}

/* 情况1~12 量化台阶下标：absPosition 乘 2 四舍五入得 0~11 */
static int positionSituationIndex(float absPosition)
{
    int index = (int) (absPosition * 2.0f + 0.5f);
    if (index < 0) index = 0;
    if (index > 11) index = 11;
    return index;
}

void DriveControl_tick(bool positionValid, float positionIndex, int32_t motor1Delta, int32_t motor2Delta)
{
    float absPosition = (positionIndex < 0.0f) ? -positionIndex : positionIndex;

    /* D 项：每 tick 更新一次状态，保持 gLastDeltaXCm 跨情况切换连续 */
    float dExtraPct = 0.0f;
    if (positionValid) {
        float deltaXCm = positionIndex * SENSOR_PITCH_CM;
        float deltaXChangeCm = deltaXCm - gLastDeltaXCm;
        if (deltaXChangeCm > CENTER_DERIVATIVE_NOISE_THRESHOLD_CM || deltaXChangeCm < -CENTER_DERIVATIVE_NOISE_THRESHOLD_CM) {
            float absChange = (deltaXChangeCm < 0.0f) ? -deltaXChangeCm : deltaXChangeCm;
            dExtraPct = CENTER_D_TERM_PCT_PER_CM * absChange;
        }
        gLastDeltaXCm = deltaXCm;
    }

    float outerPct, innerPct;
    float leftPctF, rightPctF;
    bool isTurning;
    bool leftIsOuter;
    float ceilingPct;

    if (!positionValid) {
        /* 情况13/14：丢线，用当前实际曲率判断丢线前直行还是转弯 */
        float currentCurvature = Steering_getCurrentCurvature();
        if (currentCurvature == 0.0f) {
            outerPct = kSituationOuterPct[SITUATION_LOST_STRAIGHT];
            innerPct = kSituationInnerPct[SITUATION_LOST_STRAIGHT];
            isTurning = false;
            ceilingPct = NORMAL_MAX_DRIVE_PCT;
        } else {
            outerPct = kSituationOuterPct[SITUATION_LOST_TURN];
            innerPct = kSituationInnerPct[SITUATION_LOST_TURN];
            isTurning = true;
            ceilingPct = MAX_DRIVE_PCT;
        }
        leftIsOuter = (currentCurvature >= 0.0f);
    } else {
        /* 情况1~12：按量化台阶查表 */
        int index = positionSituationIndex(absPosition);
        outerPct = kSituationOuterPct[index];
        innerPct = kSituationInnerPct[index] - dExtraPct;
        isTurning = absPosition > GRAYSCALE_MIDDLE_ZONE_MAX_ABS_POSITION;
        ceilingPct = isTurning ? MAX_DRIVE_PCT : NORMAL_MAX_DRIVE_PCT;
        leftIsOuter = (positionIndex >= 0.0f);
    }

    if (isTurning) {
        /* 电机1=右轮、电机2=左轮（motor.c/encoder.c 固定约定） */
        int32_t innerDelta = leftIsOuter ? motor1Delta : motor2Delta;
        int32_t outerDelta = leftIsOuter ? motor2Delta : motor1Delta;
        innerPct = compensateInnerBrakePct(innerPct, innerDelta, &gInnerBrakeIntegral);
        outerPct = compensateStallPct(outerPct, outerDelta, &gOuterStallIntegral, ceilingPct, OUTER_STALL_INTEGRAL_MAX_PCT);
    } else {
        /* 不转弯时不消费积分，都清零 */
        gInnerBrakeIntegral = 0.0f;
        gOuterStallIntegral = 0.0f;
    }

    if (leftIsOuter) {
        leftPctF = outerPct;
        rightPctF = innerPct;
    } else {
        rightPctF = outerPct;
        leftPctF = innerPct;
    }

    /* 全段（直线+转弯）叠加左右轮 trim，抵消左右轮机械转速差异。
     *
     * 实车现象：逆时针（左转）时右轮（外轮）速度明显比顺时针时的左轮
     * （外轮）大，且逆时针会冲出——根因是物理层左右不对称（右轮电机
     * 比左轮强，可能叠加左轮刹不住）。软件层左右镜像对称，无法自动区分，
     * 只能用 trim 手动补偿。
     *
     * ★ 调节方法：
     *   - 逆时针外轮（右轮）速度大 / 逆时针冲出 → 右轮强 → RIGHT_TRIM
     *     设负值（如 -8），让右轮所有情况都降速，抵消右轮强
     *   - 直线总往左跑偏 → 右轮快 → 同上，RIGHT_TRIM 设负
     *   - 直线总往右跑偏 → 左轮快 → LEFT_TRIM 设负
     *   - 顺时针正常就别动 LEFT_TRIM
     * 先从 RIGHT_TRIM = -5 试起，根据逆时针表现加减。
     *
     * ⚠️ trim 在内轮刹车补偿之后叠加，负 trim 会让内轮刹得更狠（突破
     * INNER_BRAKE_MAX_PCT 封顶）。对"右轮强"的补偿场景这是有利的（右轮
     * 作为内轮时刹更狠没坏处），但若发现某轮刹死过头（转弯卡顿），回调
     * trim 幅度。 */
    leftPctF  += LEFT_TRIM_PCT;
    rightPctF += RIGHT_TRIM_PCT;

    if (leftPctF > ceilingPct) leftPctF = ceilingPct;
    if (rightPctF > ceilingPct) rightPctF = ceilingPct;

    gLeftTargetPct = clampPct(leftPctF);
    gRightTargetPct = clampPct(rightPctF);

    /* 目标占空比经 ramp 爬升/下降后下发 */
    gLeftCurrentPct = rampToward(gLeftCurrentPct, gLeftTargetPct, MOTOR_PWM_RAMP_UP_STEP_PCT, MOTOR_PWM_RAMP_DOWN_STEP_PCT);
    gRightCurrentPct = rampToward(gRightCurrentPct, gRightTargetPct, MOTOR_PWM_RAMP_UP_STEP_PCT, MOTOR_PWM_RAMP_DOWN_STEP_PCT);

    Motor_setSpeed(gLeftCurrentPct, gRightCurrentPct);
}

void DriveControl_stop(void)
{
    Motor_stop();
    gLeftCurrentPct = 0;
    gRightCurrentPct = 0;
    gLeftTargetPct = 0;
    gRightTargetPct = 0;
    gInnerBrakeIntegral = 0.0f;
    gOuterStallIntegral = 0.0f;
}
