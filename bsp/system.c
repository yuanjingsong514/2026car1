/**
 * @file    system.c
 * @brief   编码器中断 + 控制定时器 + ISR
 *
 * GPIO 初始化由 SysConfig (SYSCFG_DL_GPIO_init) 完成
 * PWM 初始化由 SysConfig (SYSCFG_DL_MotorPWM_*) 完成
 * 本文件只负责: 编码器中断使能、控制定时器、中断服务
 */

#include "system.h"

volatile int32_t  g_enc_left_count  = 0;
volatile int32_t  g_enc_right_count = 0;

/* 循迹遥测变量 (line_track.c 写, main.c 读) */
volatile int16_t  g_telem_pos       = 0;
volatile int16_t  g_telem_left      = 0;
volatile int16_t  g_telem_right     = 0;

/* 接收端行缓冲 (RX_DISPLAY_MODE 用, sensor_feed_byte 写, main 读) */
volatile char     g_rx_line[RX_LINE_MAX] = {0};
volatile uint8_t  g_rx_line_ready = 0;

/*===========================================================================
 * 编码器中断使能
 *
 * SysConfig 已配好 GPIO Input+Pull-up, 这里只需:
 *   1. 设置中断触发边沿 (上升沿)
 *   2. 清除可能残留的中断标志
 *   3. 使能 GPIO 中断 + NVIC
 *===========================================================================*/
void encoder_interrupt_init(void)
{
    /* 左编码器 A 相 — PB18, 上升沿中断 (PIN>=16 用 Upper) */
    DL_GPIO_setUpperPinsPolarity(GPIOB, DL_GPIO_PIN_18_EDGE_RISE);
    DL_GPIO_clearInterruptStatus(GPIOB, DL_GPIO_PIN_18_EDGE_RISE);
    DL_GPIO_enableInterrupt(GPIOB, DL_GPIO_PIN_18_EDGE_RISE);

    /* 右编码器 A 相 — PB21, 上升沿中断 */
    DL_GPIO_setUpperPinsPolarity(GPIOB, DL_GPIO_PIN_21_EDGE_RISE);
    DL_GPIO_clearInterruptStatus(GPIOB, DL_GPIO_PIN_21_EDGE_RISE);
    DL_GPIO_enableInterrupt(GPIOB, DL_GPIO_PIN_21_EDGE_RISE);

    /* GPIOB 中断由 GROUP2_IRQHandler 处理, 使能 NVIC */
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}

/*===========================================================================
 * 控制定时器 — TIMG12, 32MHz / (8*9) ≈ 444kHz, period=2222 → ~5ms (200Hz)
 *===========================================================================*/
void control_timer_init(void)
{
    DL_TimerG_enablePower(TIMG12);

    DL_TimerG_setClockConfig(TIMG12,
        &(DL_TimerG_ClockConfig) {
            .clockSel    = DL_TIMER_CLOCK_BUSCLK,
            .divideRatio = DL_TIMER_CLOCK_DIVIDE_8,
            .prescale    = 8,
        });

    /* period = 32MHz / 72 * 0.005s ≈ 2222 */
    DL_TimerG_initTimerMode(TIMG12,
        &(DL_TimerG_TimerConfig) {
            .period     = 2222,
            .timerMode  = DL_TIMER_TIMER_MODE_PERIODIC,
            .startTimer = DL_TIMER_STOP,
        });

    DL_TimerG_enableInterrupt(TIMG12, CONTROL_TIMER_IIDX);
    NVIC_EnableIRQ(CONTROL_TIMER_IRQn);
}

/*===========================================================================
 * ISR: TIMG12 控制定时器 (每 5ms)
 *===========================================================================*/
void TIMG12_IRQHandler(void)
{
    DL_TimerG_clearInterruptStatus(TIMG12, CONTROL_TIMER_IIDX);
}

/*===========================================================================
 * ISR: GPIOB 编码器中断 (GROUP2)
 *
 * PB18=左编码器A相, PB21=右编码器A相
 * 上升沿触发后, 读 B 相电平判断方向:
 *   A↑且B=HIGH → 正转 → count++
 *   A↑且B=LOW  → 反转 → count--
 *
 * ★ 健壮性要点:
 *   1. 进入 ISR 先读引脚电平 (此时 A 相刚跳到 HIGH, 抓取最准)
 *   2. 用 EDGE_RISE 掩码清除中断标志 (官方要求, 普通PIN掩码可能清不掉)
 *   3. 清标志放在读引脚之后, 避免读电平与清标志之间又来一个边沿造成漏计
 *   4. 读 B 相电平也在此 ISR 内完成 (利用 A↑时刻 B 的相位关系判方向)
 *===========================================================================*/
void GROUP2_IRQHandler(void)
{
    /* 1. 读 A 相电平 (上升沿中断触发瞬间, A 相应为 HIGH) */
    uint32_t left_a  = DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_18);
    uint32_t right_a = DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_21);

    /* 2. 读 B 相电平 (与 A 相同步采样, 判方向) */
    uint32_t left_b  = DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_17);
    uint32_t right_b = DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_22);

    /* 3. 清除中断标志 (用 EDGE_RISE 掩码) */
    DL_GPIO_clearInterruptStatus(GPIOB,
        DL_GPIO_PIN_18_EDGE_RISE | DL_GPIO_PIN_21_EDGE_RISE);

    /* 4. 计数 — A 相 HIGH 时, B 相 HIGH=正转(+), LOW=反转(-) */
    if (left_a) {
        g_enc_left_count += (left_b) ? 1 : -1;
    }
    if (right_a) {
        g_enc_right_count += (right_b) ? 1 : -1;
    }
}
