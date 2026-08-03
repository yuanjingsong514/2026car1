/**
 * @file    main.c
 * @brief   循迹小车 — 位置PD控制 + OLED显示 + UART遥测
 *           + ICM45686 陀螺仪 + 卡尔曼滤波
 *           + AT8236 电机驱动 + 编码器 + 舵机 + S2启停 + VM电压检测
 *
 * 上电等待2s后按S2启动循迹。
 *
 * 控制: 位置PD(微分先行) → PWM百分比限幅 → AT8236 电机
 * 舵机: 大偏移时辅助转向，小偏移时保持中位
 */

#include "system.h"
#include "motor.h"
#include "encoder.h"
#include "steering.h"
#include "start_switch.h"
#include "button.h"
#include "vm_sense.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"
#include "line_track.h"
#include <math.h>

/*===========================================================================
 * SysTick 硬件毫秒时基 — 精确墙钟, 与主循环耗时解耦
 *   Cortex-M0+ 内核自带, 不占外设定时器。1ms 一次中断累加 g_systick_ms。
 *   行驶计时用 millis()-run_start_ms 算真实墙钟, 不受主循环每圈
 *   耗时(传感器UART/OLED I2C/PD等, 均>5ms)影响 —— 修"OLED时间比现实慢"。
 *===========================================================================*/
static volatile uint32_t g_systick_ms = 0;

void SysTick_Handler(void)
{
    g_systick_ms++;
}

/* 32位读在 M0+ 上是原子的, 直接返回即可 */
static uint32_t millis(void)
{
    return g_systick_ms;
}

/*===========================================================================
 * 配置
 *===========================================================================*/
#define OLED_TEST_MODE          0       /* 1=OLED纯点灯诊断, 0=正常循迹    */
#define POWERON_DELAY_MS        2000    /* 上电等待时间 (ms)              */

/* 主循环周期：5ms (200Hz) */
#define CONTROL_LOOP_DELAY_CYCLES (CPUCLK_FREQ / 200)

/* 停车: 12级线性降速到0(240ms)。
 * 收尾按速度档区分:
 *   S2 快速档(惯性大) → 反转轻刹卸残余惯性(Motor_brake)
 *   BTN1 慢速档(惯性小) → 直接断电靠减速箱自锁(Motor_stop, 无反转冲击不晃) */
#define SOFT_STOP_STEPS         12      /* 降速级数 (每级降 ~g_run_speed/12) */
#define SOFT_STOP_STEP_MS       20u     /* 每级20ms, 总降速 12×20 = 240ms */
#define BRAKE_PCT               12      /* S2快档收尾反转制动12%(轻, 减抖) */
#define BRAKE_MS                30      /* 制动30ms */

/*=== S2 快档急停 (emergencyBrakeToStop) ===
 * 跳过 240ms 降速段, 从全速直接反向硬刹 —— 那段降速里车一直在往前滑, 是惯性
 * 距离的主要来源。停住判据用编码器闭环: 定时制动不看车实际停没停, 跑道摩擦
 * 一变制动距离就变(滑地溜车/糙地刹过头), 闭环则自动适配, 换跑道不用重标。
 * BTN1/BTN2 慢档不用这个 —— 惯性小, 12级降速+断电自锁更平顺(无反转冲击)。
 *
 * ★三阶段制动(比单一力矩刹得更短也更稳):
 *   ① 满力矩 EBRAKE_PEAK_PCT —— 高速段动能最大, 这时重刹收益最高
 *   ② 速度降到 EBRAKE_PEAK_EXIT_PULSES 以下 → 换成较轻的 EBRAKE_HARD_PCT
 *      (一直满力矩会在停住瞬间把车反向推走, 表现为"停下又倒一点")
 *   ③ 停稳后再监视 EBRAKE_HOLD_MS, 期间若又动了就补一脚轻刹
 *      (悬挂/轮胎形变会让车"假停"一下, 断电后被弹性推着溜)
 *
 * 调参:
 *   制动距离还太长     → 调大 EBRAKE_PEAK_PCT (上限100)
 *   停住瞬间往后弹     → 调小 EBRAKE_HARD_PCT, 或调大 EBRAKE_PEAK_EXIT_PULSES
 *                        (更早退出满力矩阶段)
 *   停下后还会溜一点   → 调大 EBRAKE_HOLD_MS (监视更久)
 *   停稳了还在抖着刹   → 调大 EBRAKE_PULSE_EPS (放宽静止判定)
 *   误判提前收手       → 调大 EBRAKE_CONFIRM (要求连续更多次静止) */
#define EBRAKE_PEAK_PCT         70      /* ①高速段满力矩反刹70%(换最短制动距离) */
#define EBRAKE_HARD_PCT         30      /* ②低速段/补刹力矩30%(轻, 防反向推走) */
#define EBRAKE_PEAK_EXIT_PULSES 40      /* 单窗口增量≤此值 → 退出满力矩阶段 */
#define EBRAKE_POLL_MS          10u     /* 每10ms查一次编码器增量 */
#define EBRAKE_PULSE_EPS        2       /* 左右增量绝对值之和 ≤2 视为静止(容正交抖动) */
#define EBRAKE_CONFIRM          3       /* 连续3次(30ms)静止才判定真停 */
#define EBRAKE_MAX_MS           400u    /* 制动上限400ms, 超时无条件断电(防编码器故障死循环) */
#define EBRAKE_HOLD_MS          120u    /* ③停稳后再监视120ms, 发现溜车就补刹 */
#define EBRAKE_NUDGE_MS         20u     /* 补刹一次的时长 */

/* 起步软启动: 从启动起始速(越过电机死区)爬到LINE_BASE_SPEED。
 * ★不从0开始: 电机低占空比(<死区)转不动, 车静止积攒后突然窜动(小球前冲)。
 *   RAMP_START_PCT=可靠启动的最低速度, 第一级直接给到它, 避免长时间静止。
 *
 * ★恒定加速度爬坡: 占空比随时间【线性】增长 → 加速度恒定, 无 jerk 尖峰。
 *   实现要点(治钢球抖动):
 *   ① 用浮点累加而非整数除法。原写法 (target-start)*rs/(STEPS-1) 是整数除法,
 *      21% 分10级会被截断成 0/2/4/6/9/11/14/16/18/21 —— 步长在2%和3%间不规则
 *      跳动, 加速度是抖的。浮点算完再取整, 步长均匀。
 *   ② 步进间隔取小值(5ms)、级数取多, 让占空比台阶密集。PWM 只有1%分辨率
 *      (Motor_setSpeed 收整数百分比), 加密时间步是唯一能让加速度更平滑的手段。
 *   RAMP_TOTAL_MS 决定加速度大小: 加速度 ∝ (target-start)/RAMP_TOTAL_MS。
 *   钢球还抖 → 调大 RAMP_TOTAL_MS(加速度更小); 起步太拖 → 调小。 */
#define RAMP_START_PCT          30      /* 启动起始速30%(越过电机死区, 避免静止后窜动) */
#define RAMP_TOTAL_MS           600u    /* S2 快档爬坡总时长600ms */
#define RAMP_TICK_MS            5u      /* 每5ms更新一次占空比(密集台阶) */

/*=== 三个启动键各自的爬坡时长 ===
 * 加速度 ∝ (target - RAMP_START_PCT) / 爬坡时长, 所以时长越大起步越缓。
 * BTN1/BTN2 比 S2 更缓 —— 慢档本来就是为"起步不激励钢球"设的档位。
 * 还想更缓就继续调大; 起步太拖就调小。 */
#define S2_RAMP_MS              RAMP_TOTAL_MS   /* S2  快档: 600ms */
#define BTN1_RAMP_MS            1200u           /* BTN1 慢档: 1200ms(原600, 加速度减半) */
#define BTN2_RAMP_MS            1200u           /* BTN2 测试档: 1200ms(同BTN1) */

/*=== 速度档: 两键两档, 按下启动并保持该速度跑完1圈 ===
 *   S2  按下 → 快速模式 (SPEED_FAST%),  BTN1 按下 → 慢速模式 (SPEED_SLOW%)
 *   启动时把选中速度代入爬坡终点 + 循迹基速。 */
#define SPEED_FAST              51      /* S2 快速模式 51% */
#define SPEED_SLOW              46      /* BTN1 慢速模式 46% */

/*=== 弯道补速: 抵消大舵角下前轮刮擦导致的地速下降 ===
 *   |positionIndex| > CURVE_BOOST_POS 后开始线性抬速,
 *   满舵(|pos|=STEER_POS_MAX)时后轮 PWM 最多加 CURVE_BOOST_MAX_PCT%。
 *   越弯抬越多, 抵消刮擦损失, 让弯道地速接近直道。
 *   调大 CURVE_BOOST_MAX_PCT = 弯道更快(但过大会冲出赛道); 设 0 = 关闭补速。
 *   调小 CURVE_BOOST_POS = 更早开始补速(缓弯也补)。 */
#define CURVE_BOOST_POS         1.5f    /* 偏差超过此值开始补速 */
#define CURVE_BOOST_MAX_PCT     6       /* 满舵时最多补 +6% (8→4 偏保守, 回加到6) */

/* S2 短按启动: 按一下 → 启动跑1圈 (消抖由 StartSwitch_consumeToggleEvent 处理) */

/* VM 电压采样周期：每 25 个 tick (0.5s) 测一次 */
#define VM_SENSE_PERIOD_TICKS 25u

/* OLED 遥测周期：每 40 个 tick (200ms) */
#define OLED_TELEM_TICKS 40u

/* OLED 行驶计时刷新周期：每 20 个 tick (100ms)，够显示到十分位 */
#define TIME_DISPLAY_TICKS 20u

/* 自检周期：每 100 个 tick (500ms) */
#define SELFCHECK_TICKS 100u

/*=== 编码器里程换算 ===
 * 原来只有一个 ENCODER_PULSES_PER_REV=20600, 把两个本质不同的量混在一起:
 *   ① 脉冲→距离的系数(车的属性: 编码器线数×4倍频×减速比÷轮周长) —— 不随跑道变
 *   ② 跑道周长 —— 每条跑道都不一样
 * 混在一起的后果是换跑道必须重跑标定圈, 而且标出来的数没有物理意义。拆开后:
 *   换跑道 → 只改 TRACK_LENGTH_CM(卷尺量一次)
 *   换轮子/换编码器 → 只改 ENCODER_PULSES_PER_METER
 *
 * ENCODER_PULSES_PER_METER 标定方法(★不要跑整圈标):
 *   1. LAP_DEBUG_PULSE 置 1, 平地上让车直线走 5m(BTN2 测试档或手推)
 *   2. 读 OLED 的 P:xxxxx, 除以 5 就是本宏的值
 *   直线标定的理由: 跑整圈会把转弯差速、内外道走线偏差、打滑一起吸收进系数,
 *   标出来的数只在那一次的走线下成立; 直线没有这些歧义。
 *
 * ★注意打滑: 编码器装在驱动轮(MG520电机轴)上, 只知道轮子转了多少, 不知道车
 *   走了多远。跑道变滑 → 空转增多 → 脉冲偏多 → 提前判定跑完。里程系数再准也
 *   修不了这个, 根治要靠灰度传感器过起跑线判圈(不依赖轮速)。当前先用里程估算。 */
#define ENCODER_PULSES_PER_METER 4120    /* 车的属性: 直线推5m实测脉冲÷5。待实车标定 */
#define TRACK_LENGTH_CM          500     /* 跑道中心线周长(cm)。★换跑道只改这一个 */

/*=== 一圈脉冲数: 判停实际用的值 ===
 * 0 = 还没标定 → 回退到 里程系数×周长 的理论估算值。
 * 标定完(按 LAP_CAL_ENABLE 上方步骤读 OLED 的 C:xxxxx)把实测值填进来。
 *
 * 为什么实测值优先于理论估算: 理论值假设不打滑, 但编码器装在驱动轮上, 跑道
 * 越滑空转越多、脉冲越偏大。实测值把当前跑道的打滑量一起包进去了, 判停更准。
 * ★代价: 跑道摩擦变了要重标。换跑道/换地面材质后务必重跑一次标定。 */
#define TRACK_LAP_PULSES         20000   /* ★实测一圈脉冲, 0=用下面的理论估算 */

/* 判停用的一圈脉冲数: 有实测值用实测, 否则用 里程系数×周长 估算。
 * 三元运算符在宏里对 #if 不可用, 但这里只在运行时表达式中使用, 没问题。 */
#define ENCODER_PULSES_PER_REV                                          \
    ((TRACK_LAP_PULSES) > 0 ? (int32_t)(TRACK_LAP_PULSES)               \
     : (int32_t)((int64_t)ENCODER_PULSES_PER_METER                      \
                 * (int64_t)TRACK_LENGTH_CM / 100))

/*=== 三个启动键各自的停车脉冲数 ===
 * 每个键跑够自己那个脉冲数(左右绝对值平均)就停, 互不影响。
 * 起跑时 gMotor*TotalPulses 清零, 故都是从起跑算。
 *
 * 为什么分开: S2/BTN1 原来共用整圈判停(同一个值), 但两档速度不同 ——
 * 快档惯性大、制动距离长, 想停在同一个位置就得比慢档提前触发。分开之后
 * 可以各调各的, 互不干扰。
 *
 * 调法: 跑完看 OLED 顶部 R/L 值和实际停车点
 *   停早了(没到位) → 调大对应的 STOP_PULSES
 *   冲过头         → 调小 */
#define S2_STOP_PULSES          39380   /* S2  快速档(51%) 跑够即停 */
#define BTN1_STOP_PULSES        40500   /* BTN1 慢速档(46%) 跑够即停 */
#define TEST_RUN_PULSES         9900    /* BTN2 短距测试档(46%) 跑够即停 */
#define SPEED_TEST              46      /* BTN2 测试档速度(同慢速档) */

/*=== 起跑线判停 (灰度传感器主判 + 编码器兜底) ===
 * 为什么要用传感器: 编码器装在驱动轮上, 只知道轮子转了多少, 不知道车走了多远。
 * 跑道变滑 → 空转增多 → 脉冲偏多 → 提前停; 跑道变糙 → 冲过头。这个误差改
 * 里程系数是修不掉的(可观测性问题)。灰度看地面, 跟打不打滑无关 —— 过线就是
 * 过线, 停车点不再随摩擦漂移。
 *
 * 三个判据配合:
 *   ① 主判: 压到起跑线(≥LINE_BLACK_MIN 个探头读黑) → 停
 *   ② 防误触发窗口: 没跑够 gStopPulses×MIN_PCT% 不认线 —— 屏蔽起跑瞬间车头
 *      还压在起跑线上、以及中途的十字路口/斑马线
 *   ③ 漏检兜底: 跑过 gStopPulses×MAX_PCT% 还没见线 → 强制停。灰度受环境光
 *      影响可能漏检一次, 没这个兜底车会一直跑下去
 *
 * ★边沿检测必不可少: 压线要持续几十毫秒、跨好几个主循环周期, 不做边沿检测
 * 会在压线期间反复触发。用 gPrevOnLine 只在"刚压上"那一刻算数。
 *
 * 调参:
 *   压线了不停          → 调小 LINE_BLACK_MIN (要求更少探头读黑)
 *   中途误停            → 调大 LINE_STOP_MIN_PCT (窗口更晚开)
 *   经常靠兜底才停      → 灰度没看到线, 查 SENSOR_BLACK_THRESHOLD 或探头高度 */
#define LINE_BLACK_MIN          3       /* ≥3/12 探头读黑 → 判定压在横向起跑线上 */
#define LINE_STOP_MIN_PCT       99      /* 跑够阈值的99%才开始认线(防起跑/中途误触发) */
#define LINE_STOP_MAX_PCT       101     /* 超过阈值的101%还没见线 → 兜底强制停 */


/*=== BTN2 短距测试档说明 ===
 * 用途: 反复测启动/刹车时钢球的抖动, 不必每次跑整圈。
 * 450 脉冲 ≈ 11cm(按 ENCODER_PULSES_PER_METER=4120 算), 车爬坡完没多久就停。
 * ★也可以用来标定里程系数: 设成 4120×5=20600 跑直线, 看实际走了几米。 */

/* ★脉冲/圈数显示切换: 1=OLED底部显示原始脉冲数 P:xxxxx, 0=显示圈数 LAP:N
 *
 * ⚠ 这个开关同时控制整圈判停! 置 1 时 FINISH_LAPS 判停被 #if !LAP_DEBUG_PULSE
 *   整段编译掉, 车不会自动停 —— 这就是之前"按S2看不到自动停车"的原因。
 *
 * 当前 =0: 编码器判停生效(跑够 ENCODER_PULSES_PER_REV 自动停)。
 * 想看原始脉冲数调 TRACK_LAP_PULSES 时可临时置 1, 但那样车不会自停, 要靠
 * 双击 S2 急停。 */
#define LAP_DEBUG_PULSE         0

/*=== 一圈脉冲标定 ===
 * S2 只负责启动, 停车全由编码器计数触发, 所以按键抓拍那套已移除。
 * 现在的标定办法: 先用理论估算值(里程系数×周长)跑一次, 看车实际停在哪:
 *   停车点在起跑线【之前】 → 估算值偏小, 调大 TRACK_LAP_PULSES
 *   停车点冲过起跑线       → 估算值偏大, 调小
 * 每次改完重烧, 两三轮就能收敛。停车后 OLED 底部 P:xxxxx 是本轮实际跑的脉冲数,
 * 可以直接拿来当下一轮的 TRACK_LAP_PULSES 起点。
 *
 * ★运行中双击 S2 可提前急停, 此时 P: 也会冻结 —— 想在任意位置读脉冲用这招。 */
#define S2_DOUBLE_CLICK_MS      600u    /* 两次S2间隔<此值判为双击急停 */

/*===========================================================================
 * 12路灰度传感器 — 中间/外侧分区边界
 *
 * 中间2路（探头 index 5~6）对应的 position_index 范围是 -0.5~+0.5；
 * 超出这个范围就是外侧10路，舵机介入修正。
 * 这个值应与 sensor.c 的权重表对齐（12探头，weight_i=i-5.5，加权平均）。
 *===========================================================================*/

/*===========================================================================
 * 舵机脉宽标定策略（线性比例控制, 全12路）
 *  - 舵机目标脉宽 = 1500 + positionIndex × STEER_KP (连续线性映射, 无分段)
 *  - 死区(|positionIndex|≤STEER_SERVO_DEADZONE): 回中1500(吞5/6边界噪声防抖)
 *  - 满舵封顶: 脉宽限制在 [SERVO_PULSE_LEFT_US, SERVO_PULSE_RIGHT_US]
 *  - 后轮全程两轮同速 LINE_BASE_SPEED, 转向 100% 靠舵机线性纠偏
 *  STEER_KP=42: 每1.0偏差=42μs≈15°, 弯道力度足
 *===========================================================================*/
#define STEER_SERVO_DEADZONE    0.55f   /* 舵机死区:|pos|≤0.55 回中1500(吞S5/S6抖动,直道不画龙) */
#define SERVO_PULSE_LEFT_US     1000u   /* 左满舵μs */
#define SERVO_PULSE_RIGHT_US    1800u   /* 右满舵μs */

/* 丢线追舵：右转(顺时针,脉宽>1500)丢线时舵机打满到1710,把线找回来。轮速保持。 */
#define STEER_CENTER_US        1500u
#define LOSS_RIGHT_FULL_US     1800u   /* 右转丢线 → 舵机右满舵1800(顺时针救线, 同满舵) */


/*===========================================================================
 * 舵机 + 后轮差速协同循迹策略（按探头分区）
 *
 *  探头编号（站在车后往前看）：0=车最左 ... 5,6=中间 ... 11=车最右
 *   - 舵机: 全程按位置查表纠偏(6/7/8/9=1500/1570/1620/1710μs, 左舵对称)
 *   - 电机: 全程两轮同速 LINE_BASE_SPEED、不差速，转向 100% 靠舵机摆动
 *   - 丢线: 轮速冻结(last_*_pct) + 右舵救线1720μs
 *===========================================================================*/

/*===========================================================================
 * 全局缓冲区 (static 避免栈溢出)
 *===========================================================================*/
/* OLED 现在只显示行驶时间，格式化在 oled_show_time() 内用局部缓冲，
 * 原 g_ob 遥测缓冲区已不再需要。 */

#if RX_DISPLAY_MODE
/*===========================================================================
 * ★ 接收端模式 (RX_DISPLAY_MODE = 1)
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();

    DL_UART_enableInterrupt(PID_UART_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    oled_init();
    delay_cycles(CPUCLK_FREQ / 10);
    oled_clear();
    oled_show_string(0, 0, "RX READY");
    oled_show_string(2, 0, "waiting...");

    while (1) {
        if (g_rx_line_ready) {
            char loc[RX_LINE_MAX];
            uint8_t i = 0;
            while (i < (RX_LINE_MAX - 1) && g_rx_line[i] != '\0') {
                loc[i] = g_rx_line[i];
                i++;
            }
            while (i < 21) loc[i++] = ' ';
            loc[i] = '\0';
            oled_show_string(0, 0, loc);
            oled_show_string(2, 0, "got:              ");
            g_rx_line_ready = 0;
        }
        delay_cycles(CPUCLK_FREQ / 200);
    }
}

#elif OLED_TEST_MODE
/*===========================================================================
 * ★ OLED 纯点灯诊断模式 (OLED_TEST_MODE = 1)
 *
 *  只调 SYSCFG_DL_init() + oled_init()，不碰电机/ADC/编码器/UART/陀螺仪。
 *  显示 4 行字 + 每秒闪烁一次（display on/off 切换）。
 *
 *  判断标准：
 *    - 屏幕亮、闪烁         → OLED 硬件好。循迹版黑屏是主循环里外设/中断干扰，告诉我我查。
 *    - 屏幕完全不亮         → 硬件问题（代码已和能亮的 mpu6050初步运动 分支完全一致）。
 *      按下面顺序排查硬件：
 *        ① VCC 改接 3.3V！现在接 5V 极可能就是元凶（SSD1306 逻辑是 3.3V）
 *        ② 用万用表量 PA11(SCL)：3.3V 左右=程序在跑总线正常；0V=总线被拉死
 *        ③ 检查 SDA/SCL/VCC/GND 四线有无松动、接反
 *        ④ 屏可能已损坏（长期 5V），换块屏试
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();
    oled_init();

    oled_show_string(0, 0, "OLED OK");
    oled_show_string(2, 0, "SDA=PA10");
    oled_show_string(4, 0, "SCL=PA11");
    oled_show_string(6, 0, "blink..");

    uint8_t on = 1;
    while (1) {
        if (on) oled_display_on();    else oled_display_off();
        on = !on;
        delay_cycles(CPUCLK_FREQ);    /* 1s 切换一次，肉眼可见闪烁 */
    }
}

#else /* 正常循迹模式 (默认) */

/*===========================================================================
 * 全局诊断变量 (非 static，方便调试器直接查看)
 *===========================================================================*/
int32_t gMotor1TotalPulses = 0;   /* 电机1（右）累计脉冲 */
int32_t gMotor2TotalPulses = 0;   /* 电机2（左）累计脉冲 */
uint32_t gVmMilliVolts = 0;       /* 最近一次 VM 电压 (mV) */
float gLastPositionIndex = 0.0f;  /* 最近一次线位置 (换算到 -5.5~+5.5) */
bool gLastPositionValid = false;  /* 灰度数据是否有效 */
bool gSystemRunning = false;      /* S2 紧急停车用：true=跑，false=停 */
bool gSystemPaused = false;       /* S2 运行中再按暂停:true=暂停(保留进度,再按继续) */
bool gTestRunMode = false;        /* BTN2 短距测试档:true=跑够TEST_RUN_PULSES即停 */
uint32_t gS2LastPressMs = 0;      /* 运行中上次按S2的时刻(ms), 0=无。用于双击急停判定 */
int32_t gStopPulses = S2_STOP_PULSES;  /* 本轮的停车脉冲阈值, 起跑时按键设定 */
bool gPrevOnLine = false;         /* 上一轮是否压在起跑线上, 用于边沿检测 */

/*===========================================================================
 * 辅助: 一行 OLED 状态提示（固定 16 字符，左对齐补空格）
 * 用于上电分阶段诊断——任何后续初始化卡死，也能从 OLED 看到停在哪一步。
 *===========================================================================*/
static void oled_status(uint8_t page, const char *msg)
{
    char line[17];
    uint8_t i = 0;
    while (i < 16 && msg[i]) { line[i] = msg[i]; i++; }
    while (i < 16) line[i++] = ' ';
    line[i] = 0;
    oled_show_string(page, 0, line);
}

/*===========================================================================
 * 辅助: sensor_calc_position 返回 int16_t (0.01°单位), 换算到 float positionIndex
 * 新算法(加权平均 i-5.5): position = positionIndex × 100, 范围 ±550
 * 所以 posIndex = (float)position / 100.0f
 *===========================================================================*/
static float sensorPositionToIndex(int16_t position)
{
    return (float)position / 100.0f;
}

/*===========================================================================
 * 辅助: 按线位置(positionIndex, 带符号)线性映射舵机脉宽
 *   脉宽 = 1500 + positionIndex × STEER_KP, 满舵封顶到 [1000, 1750]
 *   |positionIndex|≤STEER_SERVO_DEADZONE → 回中1500(吞5/6边界噪声)
 *   线性映射无分段, 直道偏差小→舵量小, 自然丝滑。
 *===========================================================================*/
/*===========================================================================
 * 辅助: 把线位置(positionIndex)映射成舵机脉宽 (借鉴 ackermann_car 公式法)
 *
 *   死区(|positionIndex|≤STEER_SERVO_DEADZONE): 回中1500
 *   死区外: absPos 从 [死区, STEER_POS_MAX] 线性映射到 steerRatio [0,1],
 *           再两段线性插值到脉宽:
 *             右舵: 1500 + steerRatio × (1800-1500)   (每级 +60μs/index, 等间距)
 *             左舵: 1500 - steerRatio × (1500-1000)   (每级 -100μs/index, 等间距)
 *           左右不对称由满舵值(1000/1800)天然体现, 匹配机械左满舵<右满舵。
 *   满舵封顶: steerRatio clamp 到 [0,1], 脉宽自然落在 [1000, 1800]。
 *
 *   等间距公式法 vs 旧锚点查表: 无跳变(任意 index 变化脉宽连续),
 *   缓弧线平滑跟随, 不存在"S7→S8 跳60μs"这类锚点间大跳变。
 *===========================================================================*/
#define STEER_POS_MAX           5.5f    /* positionIndex 物理边缘(最外侧探头) */

static uint16_t pulseFromPositionIndex(float positionIndex)
{
    /* 死区内回中 */
    float absPos = (positionIndex < 0.0f) ? -positionIndex : positionIndex;
    if (absPos <= STEER_SERVO_DEADZONE) {
        return 1500u;
    }

    /* absPos 从 [死区, STEER_POS_MAX] 映射到 steerRatio [0,1] */
    float t = (absPos - STEER_SERVO_DEADZONE) / (STEER_POS_MAX - STEER_SERVO_DEADZONE);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    /* 两段线性插值到脉宽(借鉴 ackermann pulseFromSteerRatio) */
    float pulse;
    if (positionIndex > 0.0f) {
        /* 右舵: 1500 + t × (1800-1500) */
        pulse = 1500.0f + t * (float)(SERVO_PULSE_RIGHT_US - 1500u);
    } else {
        /* 左舵: 1500 - t × (1500-1000) */
        pulse = 1500.0f - t * (float)(1500u - SERVO_PULSE_LEFT_US);
    }

    /* 满舵封顶(机械极限, 正常情况 t≤1 已封顶, 双保险) */
    if (pulse > (float)SERVO_PULSE_RIGHT_US)  pulse = (float)SERVO_PULSE_RIGHT_US;
    if (pulse < (float)SERVO_PULSE_LEFT_US)   pulse = (float)SERVO_PULSE_LEFT_US;

    return (uint16_t)pulse;
}

/*===========================================================================
 * 辅助: 把行驶时间 (ms) 显示成 "MM:SS.D" (分:秒.十分位)
 *   run_ms 由主循环按 5ms/tick 累加，停车时冻结不涨。
 *   6x8 字体每字符 6 列，"MM:SS.D" 共 7 字符 = 42 列，
 *   128 列屏居中起始列 = (128-42)/2 = 43。
 *===========================================================================*/
static void oled_show_time(uint32_t run_ms)
{
    uint32_t total_ds = run_ms / 100;      /* 总十分之一秒 */
    uint32_t d   = total_ds % 10;          /* 十分位       */
    uint32_t sec = (total_ds / 10) % 60;   /* 秒           */
    uint32_t min = (total_ds / 600);       /* 分           */
    if (min > 99) min = 99;                /* 防溢出，封顶 99:59.9 */

    char t[8];
    t[0] = '0' + (char)(min / 10);
    t[1] = '0' + (char)(min % 10);
    t[2] = ':';
    t[3] = '0' + (char)(sec / 10);
    t[4] = '0' + (char)(sec % 10);
    t[5] = '.';
    t[6] = '0' + (char)d;
    t[7] = '\0';
    oled_show_string(3, 43, t);            /* 第3页(屏幕纵向居中), 居中列 */
}

/*===========================================================================
 * 辅助: 显示累计脉冲 (page 0, 左对齐) — 常驻, 不受 LAP_DEBUG_PULSE 影响
 *
 * ★诊断格式 "R±nnnn L±nnnn": 分别显示右轮(gMotor1)/左轮(gMotor2)的【带符号】
 *   累计脉冲, 而不是平均值。
 *   起因: 平均值 (M1+M2)/2 恒为 0 时无法区分两种故障 ——
 *     ① 两路都没计数(中断没触发/接线断)      → 显示 R0 L0
 *     ② 两路都在计数但【符号相反】互相抵消    → 显示 R+3000 L-3000
 *   ②是编码器方向符号(ENCODER_MOTOR1_DIRECTION_SIGN)配反的典型症状, 平均值
 *   看起来跟①一模一样, 必须分开显示才能定位。
 *   诊断完可改回平均值显示, 或保留 —— 分开看本来信息量就更大。
 *===========================================================================*/
static void oled_show_pulse_count(void)
{
    char t[20];
    uint8_t n = 0;
    char num[12];
    uint8_t tn;
    int32_t v;
    uint32_t u;

    /* 右轮 (电机1) */
    t[n++] = 'R';
    v = gMotor1TotalPulses;
    if (v < 0) { t[n++] = '-'; u = (uint32_t)(-v); }
    else       { t[n++] = '+'; u = (uint32_t)v;    }
    tn = 0;
    if (u == 0) num[tn++] = '0';
    while (u > 0 && tn < 11) { num[tn++] = (char)('0' + (u % 10)); u /= 10; }
    while (tn > 0) t[n++] = num[--tn];

    t[n++] = ' ';

    /* 左轮 (电机2) */
    t[n++] = 'L';
    v = gMotor2TotalPulses;
    if (v < 0) { t[n++] = '-'; u = (uint32_t)(-v); }
    else       { t[n++] = '+'; u = (uint32_t)v;    }
    tn = 0;
    if (u == 0) num[tn++] = '0';
    while (u > 0 && tn < 11) { num[tn++] = (char)('0' + (u % 10)); u /= 10; }
    while (tn > 0) t[n++] = num[--tn];

    while (n < 19) t[n++] = ' ';           /* 补空格清残留 */
    t[n] = '\0';
    oled_show_string(0, 0, t);             /* page 0, 列 0 (21字符宽, 够放) */
}

/*===========================================================================
 * 辅助: 把累计脉冲(左右平均)显示成圈数 "LAP:NN"
 *   圈数 = (右脉冲 + 左脉冲) / 2 / ENCODER_PULSES_PER_REV
 *   起跑时清零, 停车冻结。显示在 page 6(屏幕底部), 与时间(页3)同列居中。
 *===========================================================================*/
static void oled_show_laps(void)
{
    /* 同判停逻辑: 先取绝对值再平均, 防两轮符号相反抵消 */
    int32_t p1 = gMotor1TotalPulses;
    int32_t p2 = gMotor2TotalPulses;
    if (p1 < 0) p1 = -p1;
    if (p2 < 0) p2 = -p2;
    int32_t avg = (p1 + p2) / 2;

    char t[16];
    uint8_t n = 0;

#if LAP_DEBUG_PULSE
    /* 底部也显示脉冲(与 page 0 重复, 仅在需要大字对照时用) */
    t[n++] = 'P'; t[n++] = ':';
    char num[12];
    uint8_t tn = 0;
    uint32_t v = (uint32_t)avg;
    if (v == 0) num[tn++] = '0';
    while (v > 0 && tn < 11) { num[tn++] = (char)('0' + (v % 10)); v /= 10; }
    while (tn > 0) t[n++] = num[--tn];
    while (n < 9) t[n++] = ' ';            /* 补空格, 位数变少时清掉残留字符 */
#else
    uint32_t laps = (uint32_t)avg / (uint32_t)ENCODER_PULSES_PER_REV;
    t[n++] = 'L'; t[n++] = 'A'; t[n++] = 'P'; t[n++] = ':';
    char num[8];
    uint8_t tn = 0;
    if (laps == 0) num[tn++] = '0';
    uint32_t v = laps;
    while (v > 0 && tn < 7) { num[tn++] = (char)('0' + (v % 10)); v /= 10; }
    while (tn > 0) t[n++] = num[--tn];
#endif
    t[n] = '\0';
    oled_show_string(6, 43, t);            /* page 6, 居中列 */
}

/*===========================================================================
 * 辅助: 显示舵机目标脉冲 "P:NNNN" (page 0, 左对齐, 调试用)
 *   调试入弯猛打/弧线转不过时, 实时看目标脉宽变化。
 *===========================================================================*/
static void oled_show_pulse(void)
{
    uint16_t pulse = Steering_getTargetPulseUs();
    char t[10];
    uint8_t n = 0;
    t[n++] = 'P'; t[n++] = ':';
    char num[6];
    uint8_t tn = 0;
    uint16_t v = pulse;
    if (v == 0) num[tn++] = '0';
    while (v > 0 && tn < 5) { num[tn++] = (char)('0' + (v % 10)); v /= 10; }
    while (tn > 0) t[n++] = num[--tn];
    while (n < 9) t[n++] = ' ';            /* 补空格清残留 */
    t[n] = '\0';
    oled_show_string(0, 0, t);            /* page 0, 列 0 */
}

/*===========================================================================
 * 辅助: 恒定加速度起步爬坡 (阻塞, 总时长由 totalMs 指定)
 *
 *   占空比 = START + (target-START) × (已用时间 / 总时长)
 *   —— 对时间严格线性 ⇒ 加速度恒定 ⇒ 无 jerk 尖峰, 钢球不被激励。
 *
 *   浮点算完再取整(而非整数除法), 保证台阶均匀; 每 RAMP_TICK_MS 更新一次,
 *   期间照常推进 Steering_tick() 维持舵机回中。
 *
 *   ★totalMs 做成参数而非固定用 RAMP_TOTAL_MS: 三个启动键的加速度需求不同,
 *   BTN1/BTN2 要更缓的起步(见各自的 RAMP_MS 宏)。加速度 ∝ 1/totalMs。
 *===========================================================================*/
static void rampToSpeed(int16_t targetPct, uint16_t totalMs)
{
    const uint16_t ticks = (uint16_t)(totalMs / RAMP_TICK_MS);
    const float span = (float)(targetPct - RAMP_START_PCT);

    for (uint16_t k = 1; k <= ticks; k++) {
        float sp = (float)RAMP_START_PCT + span * ((float)k / (float)ticks);
        Motor_setSpeed((int16_t)sp, (int16_t)sp);
        Steering_tick();
        for (uint16_t d = 0; d < RAMP_TICK_MS; d++) {
            delay_cycles(CPUCLK_FREQ / 1000u);
        }
    }
    /* 收尾对齐到精确目标值(取整可能差1%) */
    Motor_setSpeed(targetPct, targetPct);
}

/*===========================================================================
 * 辅助: 软停车 — 从 fromPct 线性降速到 0 (阻塞)
 *
 *   fromPct 传【当前实际速度】而非 g_run_speed: 弯道里实际速度是
 *   g_run_speed + boost, 用 g_run_speed 当起点会让第一级瞬间掉最多
 *   CURVE_BOOST_MAX_PCT%, 是个加速度阶跃(钢球前冲)。
 *   降速期间照常推进 Steering_tick() 维持舵机回中。
 *===========================================================================*/
static void softStopToZero(int16_t fromPct)
{
    for (uint8_t ss = SOFT_STOP_STEPS; ss >= 1; ss--) {
        int16_t sp = (int16_t)((int32_t)fromPct * ss / SOFT_STOP_STEPS);
        Motor_setSpeed(sp, sp);
        Steering_tick();
        for (uint16_t d = 0; d < SOFT_STOP_STEP_MS; d++) {
            delay_cycles(CPUCLK_FREQ / 1000u);
        }
    }
}

/*===========================================================================
 * 辅助: 急停 — 跳过降速直接反向硬刹 (阻塞), S2 快档专用
 *
 * 与 BTN1 走的 softStopToZero()+Motor_stop() 的区别在于【去掉了降速段】:
 *   慢档流程: 12级线性降速(240ms, 车一直在往前跑) → 断电靠减速箱自锁
 *   本函数  : 直接上反向力矩 → 编码器闭环确认停住
 * 那 240ms 里车以接近满速滑行, 是惯性距离的主要来源。想"不让它有惯性运动"
 * 就必须砍掉这一段, 从全速直接切到反向制动。
 *
 * ★为什么用编码器闭环而不是定时硬刹(如 Motor_brake(pct, ms)):
 * 定时制动不看车实际停没停, 跑道摩擦一变制动效果就变 ——
 *   滑地(摩擦小) → 刹不住, 断电后继续溜车, 停车点冲过头
 *   糙地(摩擦大) → 刹过头, 车被反推一下, 钢球后仰
 * 编码器增量是唯一能直接观测"车到底停没停"的量, 用它做终止条件, 制动时长
 * 自动适配地面摩擦, 换跑道不用重标。
 *
 * 逻辑: 三阶段(满力矩 → 低速轻刹 → 停稳后监视补刹), 详见宏定义处说明。
 *   每 EBRAKE_POLL_MS 读一次左右脉冲增量之和的绝对值, 这个值既当"是否停住"
 *   的判据, 也当"当前速度"用来决定何时退出满力矩阶段。
 *   增量 ≤ EBRAKE_PULSE_EPS  → 静止计数 +1, 连续够 EBRAKE_CONFIRM 次判定真停
 *   增量 >  EBRAKE_PULSE_EPS → 还在动, 静止计数清零, 继续制动
 *   超过 EBRAKE_MAX_MS 无条件退出(防止编码器故障时死循环卡住主循环)
 * 连续确认而非单次: 单个采样窗口可能刚好落在正交解码丢步或车身回弹的瞬间,
 * 一次读到 0 不代表停稳。
 *
 * 代价(必须知道):
 *   ① 加速度阶跃很大 —— 从 +51% 瞬间切到 -EBRAKE_PEAK_PCT%(70%), 冲击比之前
 *      的 40% 更强。车上放钢球之类的东西会被甩得更厉害。要平顺就别用这个。
 *   ② 反向力矩对减速箱和电机是硬冲击, 70% 比 40% 磨损更快。
 *   ③ 阻塞时间变长 —— 最坏 EBRAKE_MAX_MS + EBRAKE_HOLD_MS(400+120ms), 期间
 *      主循环停转(只推进舵机)。停车是终态, 不影响循迹。
 *   所以只给 S2 快档用, BTN1/BTN2 仍走原来的平顺流程。
 *===========================================================================*/
static void emergencyBrakeToStop(void)
{
    /* 清掉进函数前攒下的增量, 否则第一次采样读到的是制动前的高速脉冲 */
    (void)Encoder_getMotor1DeltaAndClear();
    (void)Encoder_getMotor2DeltaAndClear();

    /* ★第一阶段: 满力矩反刹。
     * 制动力矩 ∝ 占空比, 车速最高时动能最大, 这时候给最重的刹车收益最大。
     * 用 EBRAKE_PEAK_PCT 而非全程 EBRAKE_HARD_PCT —— 前者只在高速段短暂使用,
     * 不会因为"一直重刹"把停住的车反向推走。 */
    Motor_setSpeed(-EBRAKE_PEAK_PCT, -EBRAKE_PEAK_PCT);

    uint8_t  still    = 0;
    uint16_t elapsed  = 0;
    bool     inPeak   = true;   /* 是否还在满力矩阶段 */

    while (still < EBRAKE_CONFIRM && elapsed < EBRAKE_MAX_MS) {
        for (uint16_t d = 0; d < EBRAKE_POLL_MS; d++) {
            delay_cycles(CPUCLK_FREQ / 1000u);
        }
        elapsed = (uint16_t)(elapsed + EBRAKE_POLL_MS);

        Steering_tick();                         /* 制动期间维持舵机回中 */

        int32_t d1 = Encoder_getMotor1DeltaAndClear();
        int32_t d2 = Encoder_getMotor2DeltaAndClear();

        gMotor1TotalPulses += d1;                /* 制动里程照常计入 */
        gMotor2TotalPulses += d2;

        if (d1 < 0) d1 = -d1;
        if (d2 < 0) d2 = -d2;
        int32_t speed = d1 + d2;                 /* 本窗口的"速度"(脉冲/POLL_MS) */

        /* ★第二阶段: 降到低速就减小力矩。
         * 满力矩一直刹到底会过冲 —— 车停住的那一刻反向力矩还在, 会把车往后推,
         * 表现为"停下来又倒一点/车身回弹"。速度掉到阈值以下就换成较轻的
         * EBRAKE_HARD_PCT 收尾, 既刹得住又不会反推。 */
        if (inPeak && speed <= EBRAKE_PEAK_EXIT_PULSES) {
            Motor_setSpeed(-EBRAKE_HARD_PCT, -EBRAKE_HARD_PCT);
            inPeak = false;
        }

        if (speed <= EBRAKE_PULSE_EPS) {
            still++;
        } else {
            still = 0;
        }
    }

    Motor_setSpeed(0, 0);                        /* 停稳立刻断电, 防反向推走 */

    /* ★第三阶段: 停稳后再确认一段时间, 防"假停"。
     * 车在制动末段可能因为悬挂/轮胎形变短暂静止, 断电后又被残余弹性推着溜一下。
     * 这里断电后继续监视 EBRAKE_HOLD_MS: 一旦发现又动了(超过 EPS), 补一次
     * 轻刹。这是闭环制动最容易漏掉的一环 —— 只判"停住"不判"停稳"。 */
    uint16_t held = 0;
    while (held < EBRAKE_HOLD_MS) {
        for (uint16_t d = 0; d < EBRAKE_POLL_MS; d++) {
            delay_cycles(CPUCLK_FREQ / 1000u);
        }
        held = (uint16_t)(held + EBRAKE_POLL_MS);

        Steering_tick();

        int32_t d1 = Encoder_getMotor1DeltaAndClear();
        int32_t d2 = Encoder_getMotor2DeltaAndClear();
        gMotor1TotalPulses += d1;
        gMotor2TotalPulses += d2;

        if (d1 < 0) d1 = -d1;
        if (d2 < 0) d2 = -d2;

        if ((d1 + d2) > EBRAKE_PULSE_EPS) {
            /* 又动了 → 补一脚轻刹, 并重新计时 */
            Motor_setSpeed(-EBRAKE_HARD_PCT, -EBRAKE_HARD_PCT);
            for (uint16_t d = 0; d < EBRAKE_NUDGE_MS; d++) {
                delay_cycles(CPUCLK_FREQ / 1000u);
            }
            Motor_setSpeed(0, 0);
            held = 0;
        }
    }
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    /*═══════════════════════════════════════════════════════════════
     * 阶段 0: 硬件初始化
     *   ★ OLED 最先点亮——后续任何初始化卡死都能看到停在哪一步，
     *     用来二分定位"OLED 黑屏"是代码问题还是硬件/接线问题。
     *═══════════════════════════════════════════════════════════════*/
    SYSCFG_DL_init();

    /* SysTick 1ms 时基: 重装载 = 32MHz/1000 = 32000 → 1ms 中断, 精确墙钟。 */
    SysTick_Config(CPUCLK_FREQ / 1000u);

    oled_init();                       /* 第一时间点亮 OLED */
    oled_status(0, "BOOT");

    /*--- 电机/舵机/编码器/开关/电压 ---*/
    Motor_init();
    Steering_init();
    Encoder_init();
    StartSwitch_init();
    Button_init();
    VmSense_init();
    oled_status(0, "INIT PERIPH");

    /*--- 灰度传感器 ---*/
    sensor_init();

    /* ★ UART RX 中断【暂不使能】——延后到所有外设初始化完成后再开。
     * 根因：传感器模块上电瞬间会在 TX 线上发垃圾/拉电平，若此时 UART
     * 中断已开，会触发 Overrun 等错误把 UART 锁死，导致 RX 拔着时永远
     * 收不到数据（RX 拔掉则垃圾进不来、初始化干净）。延后使能 + 清错误
     * 标志，让上电垃圾被丢弃，UART 干净就绪后再接收。 */

    /*--- 循迹控制器 ---*/
    line_track_init();

    /*═══════════════════════════════════════════════════════════════
     * 阶段 1: 上电自检 (2s)
     *═══════════════════════════════════════════════════════════════*/
    uart_putstr("SELFCHECK START\r\n");

    uint16_t wait_ms = 0;
    uint16_t selfchk = 0;

    while (wait_ms < POWERON_DELAY_MS) {
        delay_cycles(CPUCLK_FREQ / 200);
        wait_ms += 5;
        selfchk++;

        if (selfchk >= SELFCHECK_TICKS) {
            selfchk = 0;
            uart_pid_send_selfcheck();
        }
    }

    uart_putstr("SELFCHECK DONE\r\n");
    uart_putstr("TRACK\r\n");

    /*═══════════════════════════════════════════════════════════════
     * ★ 在此使能 UART RX 中断（所有外设已初始化 + 2s 自检已过，
     *   传感器模块早已上电稳定）。
     *   冲洗 UART：丢弃上电瞬间传感器发的垃圾数据、清掉所有错误标志
     *   （Overrun/Framing/Parity）和挂起的中断，确保 UART 干净就绪后再
     *   开 RX 中断接收正式数据。这是解决"RX 不拔就收不到数据"的关键。
     *═══════════════════════════════════════════════════════════════*/
    while (!DL_UART_isRXFIFOEmpty(PID_UART_INST)) {
        (void)DL_UART_receiveData(PID_UART_INST);   /* 排空 RX FIFO 里的上电垃圾 */
    }
    DL_UART_clearInterruptStatus(PID_UART_INST,
        DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_INTERRUPT_OVERRUN_ERROR | DL_UART_INTERRUPT_FRAMING_ERROR |
        DL_UART_INTERRUPT_PARITY_ERROR | DL_UART_INTERRUPT_BREAK_ERROR);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    DL_UART_enableInterrupt(PID_UART_INST,
        DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_INTERRUPT_OVERRUN_ERROR);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);
    uart_putstr("UART RX ENABLED\r\n");

    /*═══════════════════════════════════════════════════════════════
     * 阶段 2: 等待 S2 启动 — OLED 只显示行驶时间
     *   按一次 S2 开始跑并从 0 计时；再按一次停车并冻结时间显示。
     *═══════════════════════════════════════════════════════════════*/
    gSystemRunning = false;            /* ★ 上电不自动跑，等按 S2 */
    gSystemPaused = false;            /* 上电未暂停 */
    oled_clear();
    oled_show_time(0);                 /* 初始显示 00:00.0，等待启动 */

    uint32_t run_ms = 0;               /* 行驶累计时间 (ms), SysTick真实墙钟 */
    uint32_t run_start_ms = 0;         /* 起跑时刻的 SysTick 毫秒戳 */
    uint16_t tick = 0;
    uint16_t vmSenseTicks = 0;

    /* 当前行驶速度(百分比): S2启动=SPEED_FAST, BTN1启动=SPEED_SLOW。循迹全程用它。 */
    int16_t g_run_speed = SPEED_FAST;

    /* 丢线冻结: 记录最后一次实际下发的左右轮速，丢线时原样复现 */
    int16_t last_left_pct  = 0;
    int16_t last_right_pct = 0;

    while (1) {
        /*=== S2: 只负责启动 ===
         * 运行中按 S2 不再暂停 —— 停车全交给编码器计数(跑够 ENCODER_PULSES_PER_REV
         * 自动停)。这样一次按键跑完整圈, 中途误碰按键也不会打断计时和里程累计。
         *
         * ★保留紧急停车: 运行中【连按两下】S2 立即停 —— 车冲出赛道/失控时总得有
         *   办法叫停, 单击已被"忽略"占用, 所以用双击。BTN2 单击也能应急停(见下)。 */
        if (StartSwitch_consumeToggleEvent()) {
            if (!gSystemRunning) {
                /* 停止状态 → S2 启动(快速档) */
                g_run_speed = SPEED_FAST;
                gStopPulses = S2_STOP_PULSES;       /* ★本轮用S2的停车阈值 */
                gSystemRunning = true;
                gSystemPaused = false;
                run_start_ms = millis();
                run_ms = 0;
                gMotor1TotalPulses = 0;
                gMotor2TotalPulses = 0;
                /* ★起跑时车头往往就压在起跑线上。置 true 表示"当前已在线上",
                 * 这样只有【离开再回来】才产生上升沿, 不会一起步就误判过线。 */
                gPrevOnLine = true;
                gS2LastPressMs = 0;                 /* 清双击计时, 防跨轮次误判 */
                oled_clear();
                oled_show_time(run_ms);
                oled_show_laps();
                oled_show_pulse_count();

                /* 起步软启动: 恒定加速度从 RAMP_START_PCT 爬到 g_run_speed */
                Steering_holdCenter();
                rampToSpeed(g_run_speed, S2_RAMP_MS);
                run_start_ms = millis();            /* 爬坡完才开始计时 */
                /* 吃掉爬坡期间攒下的松手抖动, 否则立刻被误判成"再按一次" */
                StartSwitch_clearPending();
                Button_clearPending();
            } else {
                /* 运行中按 S2: 单击忽略, 双击(间隔<S2_DOUBLE_CLICK_MS)紧急停车 */
                uint32_t now = millis();
                if (gS2LastPressMs != 0 &&
                    (now - gS2LastPressMs) < S2_DOUBLE_CLICK_MS) {
                    /* ★双击 → 紧急停车(永久停, 同跑完整圈) */
                    gSystemRunning = false;
                    gSystemPaused = false;
                    gS2LastPressMs = 0;
                    Steering_holdCenter();
                    /* 应急场景, 与整圈判停一致: 快档硬刹不留惯性, 慢档平顺降速 */
                    if (g_run_speed >= SPEED_FAST) {
                        emergencyBrakeToStop();
                    } else {
                        softStopToZero(g_telem_left);
                        Motor_stop();
                    }
                    StartSwitch_clearPending();
                    Button_clearPending();
                    oled_show_time(run_ms);
                    oled_show_laps();               /* 冻结脉冲数, 供读数 */
                    oled_show_pulse_count();
                } else {
                    gS2LastPressMs = now;           /* 第一下, 等第二下 */
                }
            }
        } else if (Button_consumeToggleEvent()) {
            if (!gSystemRunning) {
                /* 停止状态 → BTN1 启动(慢速档) */
                g_run_speed = SPEED_SLOW;
                gStopPulses = BTN1_STOP_PULSES;     /* ★本轮用BTN1的停车阈值 */
                gSystemRunning = true;
                gSystemPaused = false;
                run_start_ms = millis();
                run_ms = 0;
                gMotor1TotalPulses = 0;
                gMotor2TotalPulses = 0;
                /* ★起跑时车头往往就压在起跑线上。置 true 表示"当前已在线上",
                 * 这样只有【离开再回来】才产生上升沿, 不会一起步就误判过线。 */
                gPrevOnLine = true;
                oled_clear();
                oled_show_time(run_ms);
                oled_show_laps();
                oled_show_pulse_count();

                Steering_holdCenter();
                rampToSpeed(g_run_speed, BTN1_RAMP_MS);
                run_start_ms = millis();
                StartSwitch_clearPending();
                Button_clearPending();
            } else if (!gSystemPaused) {
                /* 运行中 → BTN1 切到慢速档40%(不停车, 直接换速) */
                g_run_speed = SPEED_SLOW;
                Motor_setSpeed(g_run_speed, g_run_speed);
                g_telem_left  = g_run_speed;
                g_telem_right = g_run_speed;
            }
            /* 暂停中按 BTN1: 忽略(避免暂停状态切速造成混乱) */
        } else if (Button2_consumeToggleEvent()) {
            if (!gSystemRunning) {
                /* 停止状态 → BTN2 启动(短距测试档: 跑够 TEST_RUN_PULSES 即停) */
                g_run_speed = SPEED_TEST;
                gStopPulses = TEST_RUN_PULSES;  /* 测试档走 gTestRunMode 分支, 这里同步防串轮 */
                gSystemRunning = true;
                gSystemPaused = false;
                gTestRunMode = true;            /* ★标记为测试档 */
                run_start_ms = millis();
                run_ms = 0;
                gMotor1TotalPulses = 0;
                gMotor2TotalPulses = 0;
                /* ★起跑时车头往往就压在起跑线上。置 true 表示"当前已在线上",
                 * 这样只有【离开再回来】才产生上升沿, 不会一起步就误判过线。 */
                gPrevOnLine = true;
                oled_clear();
                oled_show_time(run_ms);
                oled_show_laps();
                oled_show_pulse_count();

                Steering_holdCenter();
                rampToSpeed(g_run_speed, BTN2_RAMP_MS);
                run_start_ms = millis();
                StartSwitch_clearPending();
                Button_clearPending();
            } else {
                /* 运行/暂停中按 BTN2 → 立即软停车(应急停) */
                gSystemRunning = false;
                gSystemPaused = false;
                gTestRunMode = false;
                Steering_holdCenter();
                softStopToZero(g_run_speed);
                Motor_stop();
                StartSwitch_clearPending();
                Button_clearPending();
            }
        }

        /*=== 读编码器增量 ===*/
        int32_t motor1Delta = Encoder_getMotor1DeltaAndClear();
        int32_t motor2Delta = Encoder_getMotor2DeltaAndClear();
        gMotor1TotalPulses += motor1Delta;
        gMotor2TotalPulses += motor2Delta;
        g_enc_left_count  += motor2Delta;
        g_enc_right_count += motor1Delta;

        /*=== VM 电压采样 (每 0.5s) ===*/
        vmSenseTicks++;
        if (vmSenseTicks >= VM_SENSE_PERIOD_TICKS) {
            vmSenseTicks = 0;
            gVmMilliVolts = VmSense_getVoltageMilliVolts();
        }

        /*=== 停止/暂停状态：只推进舵机，不跑控制逻辑，时间冻结不涨 ===
         * ★仍然刷新脉冲显示: 停车后要读脉冲数调各键的 STOP_PULSES, 而且手推
         *   轮子就能看到计数变化, 不用起跑就能确认编码器工作正常。 */
        if (!gSystemRunning || gSystemPaused) {
            Steering_tick();
            tick++;
            if (tick >= TIME_DISPLAY_TICKS) {
                tick = 0;
                oled_show_pulse_count();
            }
            delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
            continue;
        }

        /*=== 行驶计时: SysTick 真实墙钟, 跟循环耗时无关 ===*/
        run_ms = millis() - run_start_ms;

        /*=== 读灰度传感器位置 ===
         * sensor_calc_position() 返回 int16_t position (范围约 -550~+550)
         * 转为 float positionIndex (范围约 -5.5~+5.5) */
        int16_t position = sensor_calc_position();

        /*=== BTN2 短距测试档停车: 跑够 TEST_RUN_PULSES 个脉冲即停 ===
         *   独立于整圈逻辑, 不受 LAP_DEBUG_PULSE 开关影响。
         *   收尾直接断电(不反转刹车), 避免加速度变号激励钢球。 */
        if (gTestRunMode) {
            /* 同整圈判停: 先取绝对值再平均, 防两轮符号相反互相抵消 */
            int32_t p1 = gMotor1TotalPulses;
            int32_t p2 = gMotor2TotalPulses;
            if (p1 < 0) p1 = -p1;
            if (p2 < 0) p2 = -p2;
            int32_t avg_pulses = (p1 + p2) / 2;
            if (avg_pulses >= TEST_RUN_PULSES) {
                gSystemRunning = false;
                gSystemPaused = false;
                gTestRunMode = false;
                Steering_holdCenter();
                softStopToZero(g_run_speed);
                Motor_stop();
                StartSwitch_clearPending();
                Button_clearPending();
                oled_show_time(run_ms);
                oled_show_laps();
                oled_show_pulse_count();
                Steering_tick();
                delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
                continue;
            }
        }

        /*=== 停车判定: 起跑线主判 + 编码器兜底 ===
         *   主判据是灰度过线 —— 跟打滑无关, 停车点不随跑道摩擦漂移。
         *   编码器退化成两个"门闸": 太早不认线(防误触发), 太晚强制停(防漏检)。
         *
         *   ★用【绝对值】再平均, 而不是先平均: 两轮编码器方向符号如果配反了
         *   (ENCODER_MOTOR1_DIRECTION_SIGN 与实际安装不符), 直接相加会一正一负
         *   互相抵消, avg 恒为 0 → 判停永不触发, 车一直跑。
         *   取绝对值后, 不管符号怎么配, 走过的里程都能正确累计。
         *   代价: 原地打转(左右反向)也会被算成里程, 但循迹车不会这么跑。
         *
         *   ★标定模式(LAP_DEBUG_PULSE=1)下禁用自动停车, 好让车自由跑。 */
#if !LAP_DEBUG_PULSE
        {
            int32_t p1 = gMotor1TotalPulses;
            int32_t p2 = gMotor2TotalPulses;
            if (p1 < 0) p1 = -p1;
            if (p2 < 0) p2 = -p2;
            int32_t avg_pulses = (p1 + p2) / 2;

            /* 起跑线检测: 大部分探头同时读黑 = 压在横向黑线上。
             * 边沿检测 —— 压线持续几十毫秒会跨好几个主循环周期, 只在"刚压上"
             * 的那一轮算数, 否则压线期间会反复触发。 */
            bool on_line = (sensor_get_black_count() >= LINE_BLACK_MIN);
            bool line_edge = (on_line && !gPrevOnLine);
            gPrevOnLine = on_line;

            /* 两道门闸: 跑够 MIN_PCT% 才开始认线(防起跑瞬间和中途十字误触发),
             *          超过 MAX_PCT% 还没见线就强制停(防灰度漏检导致车不停) */
            int32_t gate_min = gStopPulses / 100 * LINE_STOP_MIN_PCT;
            int32_t gate_max = gStopPulses / 100 * LINE_STOP_MAX_PCT;

            bool should_stop = (line_edge && avg_pulses >= gate_min)  /* 主判: 过线 */
                            || (avg_pulses >= gate_max);              /* 兜底: 漏检 */

            if (should_stop) {
                gSystemRunning = false;              /* 永久停(同S2停) */
                gSystemPaused = false;               /* 清暂停标志 */
                Steering_holdCenter();
                /*=== 收尾按速度档 ===
                 * S2快档: 急停 —— 跳过降速段直接反向硬刹。那 240ms 降速里车以
                 *   接近满速滑行, 是惯性距离的主要来源, 要"不让它有惯性运动"
                 *   就得砍掉。代价是加速度阶跃大(见 emergencyBrakeToStop 注释)。
                 * BTN1慢档: 惯性小, 保持原来的平顺流程(12级降速+断电自锁)。 */
                if (g_run_speed >= SPEED_FAST) {
                    emergencyBrakeToStop();             /* S2快档: 不降速, 直接硬刹 */
                } else {
                    softStopToZero(g_telem_left);       /* BTN1慢档: 12级线性降速 */
                    Motor_stop();                       /* 断电, 减速箱自锁(无反转冲击) */
                }
                /* 吃掉软停车期间的抖动, 否则跑完停下立刻被误判成按键→ 自动重启 */
                StartSwitch_clearPending();
                Button_clearPending();
                oled_show_time(run_ms);              /* 冻结最终时间 */
                oled_show_laps();                    /* 冻结最终圈数 */
                oled_show_pulse_count();             /* 冻结最终脉冲数, 供调 TRACK_LAP_PULSES */
                Steering_tick();
                delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
                continue;
            }
        }
#endif /* !LAP_DEBUG_PULSE */

        /*=== 舵机 + 后轮协同(全程线性P)===
         *   正常循迹: 舵机=1500+pos×STEER_KP 线性纠偏 + 两轮同速
         *   两侧急弯(探头1+10同时): 回中 + 两轮同速
         *   全白丢线 → 轮速冻结 + 右舵救线1710μs */
        bool left_outer  = sensor_get_raw(1);    /* 左急弯: 探头1(12路启用, 原2) */
        bool right_outer = sensor_get_raw(10);   /* 右急弯: 探头10(原9); 留0/11作极限冗余 */

        if (left_outer && right_outer) {
            /* 两侧急弯同时触发（十字/T 字/全黑）→ 当作直行，回中 + 两轮同速 */
            Steering_holdCenter();
            Motor_setSpeed(g_run_speed, g_run_speed);
            g_telem_left  = g_run_speed;
            g_telem_right = g_run_speed;
            last_left_pct  = g_run_speed;
            last_right_pct = g_run_speed;
        } else if (sensor_is_lost()) {
            /* 全白丢线 → 轮速冻结(复现上次有效输出)；舵机按丢线方向救线：
             *   右舵丢线(车头已右偏,顺时针) → 舵机打满右满舵(1780μs)把线找回来；
             *   左舵丢线/从未识别到线    → 维持上次目标脉宽(天然冻结)。 */
            gLastPositionValid = false;
            Motor_setSpeed(last_left_pct, last_right_pct);
            g_telem_left  = last_left_pct;
            g_telem_right = last_right_pct;
            /* 用丢线前最后一个有效位置判定方向 */
            if (gLastPositionIndex > 0.0f) {
                Steering_setPulseUs(LOSS_RIGHT_FULL_US);   /* 右舵丢线 → 右满舵救线 */
            }
            /* 左舵丢线: 舵机不碰, Steering_tick 维持上次目标脉宽, 天然冻结 */
        } else {
            /* === 正常循迹: 全程查表/线性P舵机 + 两轮同速 === */
            float positionIndex = sensorPositionToIndex(position);

            /* 舵机: 线性映射 1500 + pos×STEER_KP(死区内回中, 满舵封顶) */
            Steering_setPulseUs(pulseFromPositionIndex(positionIndex));

            /*=== 弯道补速: 偏差越大(舵角越大)后轮 PWM 抬越多, 抵消前轮刮擦 ===
             * |pos| 从 CURVE_BOOST_POS 到 STEER_POS_MAX 线性映射到 [0, MAX_PCT]。 */
            float absPos = (positionIndex < 0.0f) ? -positionIndex : positionIndex;
            int16_t boost = 0;
            if (absPos > CURVE_BOOST_POS) {
                float bt = (absPos - CURVE_BOOST_POS) / (STEER_POS_MAX - CURVE_BOOST_POS);
                if (bt > 1.0f) bt = 1.0f;
                boost = (int16_t)(bt * (float)CURVE_BOOST_MAX_PCT);
            }
            int16_t curve_speed = g_run_speed + boost;
            if (curve_speed > 100) curve_speed = 100;   /* PWM 上限封顶 */

            /* 电机: 两轮同速(直道=g_run_speed, 弯道+boost), 转向靠舵机(无差速)。 */
            Motor_setSpeed(curve_speed, curve_speed);
            g_telem_left  = curve_speed;
            g_telem_right = curve_speed;
            last_left_pct  = curve_speed;
            last_right_pct = curve_speed;
        }

        /*=== 舵机平滑步进 ===*/
        Steering_tick();

        /*=== OLED 行驶计时 + UART 遥测 (每 100ms) ===
         * OLED 只显示行驶时间 MM:SS.D，其余信息全部移除。
         * UART 遥测保留（PB6-TX 上位机仍可看轮速/位置）。 */
        tick++;
        if (tick >= TIME_DISPLAY_TICKS) {
            tick = 0;
            uart_pid_send_telemetry();
            /* oled_show_pulse(); */        /* page 0: 舵机目标脉冲(调试) - 已禁用 */
            oled_show_time(run_ms);
            oled_show_laps();              /* 圈数显示(page 6) */
            oled_show_pulse_count();       /* 累计脉冲(page 0) - 实时看里程 */
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CONTROL_LOOP_DELAY_CYCLES);
    }
}

#endif /* 正常循迹模式 */
