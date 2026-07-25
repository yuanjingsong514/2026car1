/**
 * @file    button.c
 * @brief   按键模块 — 软件消抖, 检测按下事件
 *
 * PB16 外部上拉, 按下=GND → DL_GPIO_readPins 返回 0
 */

#include "button.h"

/*===========================================================================
 * 消抖状态机
 *
 * IDLE →(按下)→ DEBOUNCE →(稳定N次)→ PRESSED →(释放)→ IDLE
 *===========================================================================*/
typedef enum {
    BTN_IDLE = 0,
    BTN_DEBOUNCE,
    BTN_PRESSED,
} btn_state_t;

static btn_state_t s_state    = BTN_IDLE;
static uint8_t     s_counter  = 0;         /* 消抖计数 (5ms/tick) */
static uint8_t     s_debounce_ticks;       /* 消抖所需的 5ms tick 数 */

/*===========================================================================
 * 初始化
 *===========================================================================*/
void button_init(void)
{
    s_state    = BTN_IDLE;
    s_counter  = 0;
    s_debounce_ticks = (BUTTON_DEBOUNCE_MS + 4) / 5;  /* 50ms → 10 ticks */
}

/*===========================================================================
 * 按键扫描 — 每 5ms 调用一次
 * 返回 true 表示检测到一次有效按下 (单次触发)
 *===========================================================================*/
bool button_check_press(void)
{
    bool down = button_is_down();

    switch (s_state) {
    case BTN_IDLE:
        if (down) {
            s_state   = BTN_DEBOUNCE;
            s_counter = 0;
        }
        return false;

    case BTN_DEBOUNCE:
        if (down) {
            s_counter++;
            if (s_counter >= s_debounce_ticks) {
                s_state = BTN_PRESSED;
                return true;                    /* 有效按下! */
            }
        } else {
            s_state = BTN_IDLE;                 /* 抖动, 回到空闲 */
        }
        return false;

    case BTN_PRESSED:
        if (!down) {
            s_state = BTN_IDLE;                 /* 释放后可以再次按下 */
        }
        return false;

    default:
        s_state = BTN_IDLE;
        return false;
    }
}
