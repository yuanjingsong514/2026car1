/**
 * @file    button.h
 * @brief   按键模块 — PB16, 外部上拉, 软件消抖
 *
 * 按键: PB16, 按下=GND (需在 SysConfig 配置 Input + Pull-up)
 */

#ifndef __BUTTON_H__
#define __BUTTON_H__

#include "system.h"

/*===========================================================================
 * 按键引脚
 *===========================================================================*/
#define BUTTON_PORT              GPIOB
#define BUTTON_PIN               DL_GPIO_PIN_16
#define BUTTON_DEBOUNCE_MS       50      /* 消抖时间 (ms)              */

/*===========================================================================
 * 函数声明
 *===========================================================================*/

void button_init(void);

/**
 * @brief 按键扫描 (每 5ms 调用一次)
 *        内部维护消抖状态机，检测到有效按下时返回 true
 */
bool button_check_press(void);

/**
 * @brief 读取按键当前电平 (0=按下, 1=释放)
 */
static inline bool button_is_down(void)
{
    return (DL_GPIO_readPins(BUTTON_PORT, BUTTON_PIN) == 0);
}

#endif /* __BUTTON_H__ */
