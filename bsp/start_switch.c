/**
 * @file    start_switch.c
 * @brief   板载 S2 按键 — 启停开关，软件消抖
 *
 * 引脚：PB21（板载 S2，SysConfig GPIO_S2）
 *
 * 消抖：15 个主循环 tick × 20ms = 300ms，复用在"板级文档建议 200~300ms"上限。
 * 中断只置标记，真正的消抖计时和状态翻转由 StartSwitch_consumeToggleEvent()
 * 在主循环节奏下推进——不需要额外占用硬件定时器。
 */

#include "start_switch.h"
#include "ti_msp_dl_config.h"

/* 消抖窗口：15 个主循环 tick × 20ms = 300ms */
#define DEBOUNCE_TICKS 15u

/* 中断只置这个标记 */
static volatile bool gPendingPress = false;
static uint16_t gDebounceTicksRemaining = 0;

void StartSwitch_init(void)
{
    /* 跟 encoder.c 的 Encoder_init() 使能的是同一条 NVIC 线（S2 和编码器
     * 都在 PORTB 上），NVIC_EnableIRQ 本身幂等，两边都调用一次互不冲突。 */
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
}

void StartSwitch_handlePendingEvent(void)
{
    gPendingPress = true;
    DL_GPIO_clearInterruptStatus(GPIO_S2_PORT, GPIO_S2_PIN_S2_PIN);
}

bool StartSwitch_consumeToggleEvent(void)
{
    if (gDebounceTicksRemaining > 0) {
        /* 还在消抖窗口内，吃掉所有中断（含机械抖动） */
        gDebounceTicksRemaining--;
        gPendingPress = false;
        return false;
    }

    if (gPendingPress) {
        gPendingPress = false;

        /* ★电平复核: 中断只说明"某一刻有过边沿", 不代表现在还按着。
         * 抬车/放车时的机械震动会让按键触点瞬间通断, 产生几微秒的脉冲 ——
         * 中断照样触发, 但手并没有按下去。原来只看 gPendingPress 就认账,
         * 所以搬动车子会莫名启动。
         * 这里回读引脚: 真按下时手指会按住至少几十毫秒, 电平持续为低;
         * 震动脉冲早已弹回高电平, 直接丢弃。 */
        if (!StartSwitch_isPressed()) {
            return false;                    /* 抖动, 不是真按键 */
        }

        gDebounceTicksRemaining = DEBOUNCE_TICKS;
        return true;
    }

    return false;
}

void StartSwitch_clearPending(void)
{
    gPendingPress = false;
    gDebounceTicksRemaining = DEBOUNCE_TICKS;
}

bool StartSwitch_isPressed(void)
{
    /* 内部上拉+按下接地: 读到0(低电平)=按下 */
    return (DL_GPIO_readPins(GPIO_S2_PORT, GPIO_S2_PIN_S2_PIN) == 0);
}
