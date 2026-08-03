/**
 * @file    start_switch.h
 * @brief   板载 S2 按键 — 启停开关接口
 */

#ifndef __START_SWITCH_H__
#define __START_SWITCH_H__

#include <stdbool.h>

/* ============================================================
 * 板载 S2 按键：启停开关
 *
 * 引脚：PB21（SysConfig GPIO_S2），下降沿中断 + 内部上拉。
 *
 * 按一次 S2，在"运行"和"停止"之间切换：
 *   运行：正常巡线、电机工作
 *   停止：舵机回中、电机停转，忽略传感器数据
 *
 * 消抖：复用主循环 20ms tick，中断只置标记，消抖计时由
 * StartSwitch_consumeToggleEvent() 在主循环每次调用时推进。
 * ============================================================ */

/* 使能 S2 中断。必须在 SYSCFG_DL_init() 之后调用一次。 */
void StartSwitch_init(void);

/* 主循环每次调用一次（推进消抖计时）。如果这次调用期间发生了一次
 * 消抖通过的按键事件，返回 true（调用方据此翻转"运行/停止"状态）。 */
bool StartSwitch_consumeToggleEvent(void);

/* 由 encoder.c 的 GROUP1_IRQHandler 调用 —— S2 和编码器共用 PORTB 的
 * GROUP1_IRQHandler，encoder.c 已经在共享的 IIDX 寄存器里循环读出并确认
 * 是 S2 事件后才调用这个函数。这里只做"置标记 + 清中断标志"。 */
void StartSwitch_handlePendingEvent(void);

/* 清掉尚未消费的按键标记, 并重置消抖窗口。
 * 用在阻塞动作(启动爬坡/软停车)结束后 —— 阻塞期间主循环停转, 消抖计时不推进,
 * 但 GPIO 中断照常把松手抖动记成 pending。不清的话阻塞一结束就被当成新按键
 * 事件消费, 状态立刻再翻转一次(表现为"按了没反应"/"刚启动又停"). */
void StartSwitch_clearPending(void);

/* 读取 S2 当前是否被按住( true=按住, false=松开 )。
 * 用于长按判定: 主循环累计按住时长, 达到阈值触发动作。
 * 内部上拉+按下接地, 所以读到的电平=0表示按下。 */
bool StartSwitch_isPressed(void);

#endif /* __START_SWITCH_H__ */
