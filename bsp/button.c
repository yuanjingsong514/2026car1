/**
 * @file    button.c
 * @brief   扩展按键 BTN1(PB22) / BTN2(PB23) — 软件消抖, 事件标记
 *
 * 引脚: PB22 (BTN1, 慢速档启动) / PB23 (BTN2, 短距测试档)
 *       均为 SysConfig GPIO_BUTTONS 组
 *
 * 消抖: 复用主循环 tick, 15 tick × 20ms = 300ms 窗口(同 start_switch)。
 * 中断只置标记, 消抖计时和事件交付由 Button_consumeToggleEvent() 推进。
 * 两个键各自独立一套标记与消抖计时, 互不干扰。
 */

#include "button.h"
#include "ti_msp_dl_config.h"

/* 消抖窗口: 15 个主循环 tick × 20ms = 300ms */
#define DEBOUNCE_TICKS 15u

/* 中断只置这个标记 */
static volatile bool gPendingPress = false;
static uint16_t gDebounceTicksRemaining = 0;

/* BTN2 独立一套 */
static volatile bool gPendingPress2 = false;
static uint16_t gDebounceTicksRemaining2 = 0;

void Button_init(void)
{
    /* 与 S2/编码器共用同一条 NVIC 线(GPIOB), 幂等。BTN1/BTN2 同组同线。 */
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
}

void Button_handlePendingEvent(void)
{
    gPendingPress = true;
    DL_GPIO_clearInterruptStatus(GPIO_BUTTONS_PORT, GPIO_BUTTONS_BTN1_PIN);
}

void Button2_handlePendingEvent(void)
{
    gPendingPress2 = true;
    DL_GPIO_clearInterruptStatus(GPIO_BUTTONS_PORT, GPIO_BUTTONS_BTN2_PIN);
}

void Button_clearPending(void)
{
    gPendingPress = false;
    gDebounceTicksRemaining = DEBOUNCE_TICKS;
    gPendingPress2 = false;
    gDebounceTicksRemaining2 = DEBOUNCE_TICKS;
}

bool Button_isPressed(void)
{
    /* 内部上拉+按下接地: 读到0(低电平)=按下 */
    return (DL_GPIO_readPins(GPIO_BUTTONS_PORT, GPIO_BUTTONS_BTN1_PIN) == 0);
}

bool Button2_isPressed(void)
{
    return (DL_GPIO_readPins(GPIO_BUTTONS_PORT, GPIO_BUTTONS_BTN2_PIN) == 0);
}

bool Button_consumeToggleEvent(void)
{
    if (gDebounceTicksRemaining > 0) {
        /* 还在消抖窗口内, 吃掉所有中断(含机械抖动) */
        gDebounceTicksRemaining--;
        gPendingPress = false;
        return false;
    }

    if (gPendingPress) {
        gPendingPress = false;

        /* ★电平复核: 中断只说明"某一刻有过边沿", 不代表现在还按着。搬动车子
         * 时的机械震动会让触点瞬间通断, 中断照样触发但手并没按下去。
         * 真按下时电平会持续为低几十毫秒, 震动脉冲早已弹回高电平。 */
        if (!Button_isPressed()) {
            return false;                    /* 抖动, 不是真按键 */
        }

        gDebounceTicksRemaining = DEBOUNCE_TICKS;
        return true;
    }

    return false;
}

bool Button2_consumeToggleEvent(void)
{
    if (gDebounceTicksRemaining2 > 0) {
        gDebounceTicksRemaining2--;
        gPendingPress2 = false;
        return false;
    }

    if (gPendingPress2) {
        gPendingPress2 = false;

        if (!Button2_isPressed()) {
            return false;                    /* 抖动, 不是真按键 */
        }

        gDebounceTicksRemaining2 = DEBOUNCE_TICKS;
        return true;
    }

    return false;
}
