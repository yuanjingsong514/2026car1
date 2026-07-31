/**
 * @file    button.h
 * @brief   扩展按键 BTN1(PB22) — 慢速模式启动键
 *
 * 引脚: PB22 (SysConfig GPIO_BUTTONS/BTN1), 下降沿中断 + 内部上拉。
 * 与 S2/编码器共用 PORTB 的 GROUP1_IRQHandler, 由 encoder.c 的 IIDX
 * 分发调用 Button_handlePendingEvent()。
 *
 * 消抖机制复用主循环节奏(同 start_switch): 中断只置标记,
 * Button_consumeToggleEvent() 在主循环推进消抖计时, 消抖通过返回 true。
 */

#ifndef __BUTTON_H__
#define __BUTTON_H__

#include <stdbool.h>

/* 使能 BTN1 中断(NVIC 线与 S2/编码器相同, 调用幂等)。SYSCFG_DL_init 之后调一次。 */
void Button_init(void);

/* 由 GROUP1_IRQHandler 调用: 置按下标记 + 清中断标志。 */
void Button_handlePendingEvent(void);

/* 主循环每次调用一次(推进消抖)。消抖通过的一次按下返回 true。 */
bool Button_consumeToggleEvent(void);

#endif /* __BUTTON_H__ */
