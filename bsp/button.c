/**
 * @file    button.c
 * @brief   扩展按键 BTN1(PB22) — 软件消抖, 事件标记
 *
 * 引脚: PB22 (板载扩展键, SysConfig GPIO_BUTTONS/BTN1)
 *
 * 消抖: 复用主循环 tick, 15 tick × 20ms = 300ms 窗口(同 start_switch)。
 * 中断只置标记, 消抖计时和事件交付由 Button_consumeToggleEvent() 推进。
 */

#include "button.h"
#include "ti_msp_dl_config.h"

/* 消抖窗口: 15 个主循环 tick × 20ms = 300ms */
#define DEBOUNCE_TICKS 15u

/* 中断只置这个标记 */
static volatile bool gPendingPress = false;
static uint16_t gDebounceTicksRemaining = 0;

void Button_init(void)
{
    /* 与 S2/编码器共用同一条 NVIC 线(GPIOB), 幂等。 */
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
}

void Button_handlePendingEvent(void)
{
    gPendingPress = true;
    DL_GPIO_clearInterruptStatus(GPIO_BUTTONS_PORT, GPIO_BUTTONS_BTN1_PIN);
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
        gDebounceTicksRemaining = DEBOUNCE_TICKS;
        return true;
    }

    return false;
}
