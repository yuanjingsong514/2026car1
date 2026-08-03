/**
 * @file    button.h
 * @brief   扩展按键 BTN1(PB22) / BTN2(PB23)
 *
 * BTN1: 慢速模式启动键。BTN2: 短距测试键(跑固定脉冲数即停)。
 * 引脚均为 SysConfig GPIO_BUTTONS 组, 下降沿中断 + 内部上拉。
 * 与 S2/编码器共用 PORTB 的 GROUP1_IRQHandler, 由 encoder.c 的 IIDX
 * 分发调用 ButtonX_handlePendingEvent()。
 *
 * 消抖机制复用主循环节奏(同 start_switch): 中断只置标记,
 * ButtonX_consumeToggleEvent() 在主循环推进消抖计时, 消抖通过返回 true。
 * 两键各自独立标记与计时。
 */

#ifndef __BUTTON_H__
#define __BUTTON_H__

#include <stdbool.h>

/* 使能 BTN1/BTN2 中断(NVIC 线与 S2/编码器相同, 调用幂等)。SYSCFG_DL_init 之后调一次。 */
void Button_init(void);

/* 由 GROUP1_IRQHandler 调用: 置按下标记 + 清中断标志。 */
void Button_handlePendingEvent(void);
void Button2_handlePendingEvent(void);

/* 主循环每次调用一次(推进消抖)。消抖通过的一次按下返回 true。 */
bool Button_consumeToggleEvent(void);
bool Button2_consumeToggleEvent(void);

/* 清掉尚未消费的按键标记, 并重置消抖窗口(BTN1+BTN2 一起清)。
 * 用在阻塞动作(启动爬坡/软停车)结束后 —— 阻塞期间主循环停转, 消抖计时不推进,
 * 但 GPIO 中断照常把松手抖动记成 pending, 不清就会被误判成新按键事件。 */
void Button_clearPending(void);

/* 读取按键当前是否被按住( true=按住 )。内部上拉+按下接地, 读到0=按下。
 * 用途: consumeToggleEvent 内部做电平复核 —— 中断只说明"某一刻有过边沿",
 * 搬动车子时的机械震动也会产生瞬时脉冲。回读电平能把震动和真按下区分开。 */
bool Button_isPressed(void);
bool Button2_isPressed(void);

#endif /* __BUTTON_H__ */
