/**
 * @file    main.c
 * @brief   传感器循迹 + OLED + 按键控制圈数
 */
#include "system.h"
#include "motor.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"

/*===========================================================================
 * 参数
 *===========================================================================*/
#define CROSS_BLACK_THRESHOLD   7       /* >=7 黑 → 转弯 */
#define TURNS_PER_LAP           4       /* 4 弯 = 1 圈   */
#define BTN_SHORT_MAX           100     /* 短按 <500ms   */
#define BTN_LONG_MIN            200     /* 长按 >=1s     */
#define POWERON_GRACE_TICKS     400     /* 上电保护 2s   */

typedef enum {
    STATE_WAITING = 0,
    STATE_RUNNING = 1,
    STATE_DONE    = 2
} car_state_t;

static car_state_t s_state          = STATE_WAITING;
static uint16_t    s_poweron_ticks  = 0;
static uint16_t    s_btn_hold_ticks = 0;
static uint8_t     s_turn_count     = 0;
static uint8_t     s_actual_lap     = 0;
static bool        s_was_cross      = false;

void UART1_IRQHandler(void)
{
    if (DL_UART_Main_getPendingInterrupt(PID_UART_INST) == DL_UART_MAIN_IIDX_RX) {
        sensor_feed_byte(DL_UART_Main_receiveData(PID_UART_INST));
    }
}

int main(void)
{
    SYSCFG_DL_init();
    motor_start();
    sensor_init();

    /* UART 必须在 OLED 之前使能, 否则 OLED 卡住会阻塞传感器 */
    DL_UART_Main_enableInterrupt(PID_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    oled_init();  /* OLED 在 UART 之后就绪之后初始化 */

    uint16_t tick = 0;
    int16_t  left = 0, right = 0, pos = 0;

    while (1) {
        /*=== 上电保护 ===*/
        if (s_poweron_ticks < POWERON_GRACE_TICKS)
            s_poweron_ticks++;

        /*=== 按键轮询 ===*/
        if (s_poweron_ticks >= POWERON_GRACE_TICKS) {
            if (!DL_GPIO_readPins(BUTTON_PORT, BUTTON_PIN)) {
                s_btn_hold_ticks++;
            } else {
                if (s_btn_hold_ticks >= 5 && s_btn_hold_ticks < BTN_SHORT_MAX) {
                    if (s_state == STATE_WAITING || s_state == STATE_DONE) {
                        if (s_state == STATE_DONE)
                            s_state = STATE_WAITING;
                        g_lap_count++;
                        if (g_lap_count > 5) g_lap_count = 1;
                    }
                }
                s_btn_hold_ticks = 0;
            }

            if (s_btn_hold_ticks >= BTN_LONG_MIN) {
                if (s_state == STATE_WAITING) {
                    s_state = STATE_RUNNING;
                    s_actual_lap = 0;
                    s_turn_count = 0;
                    s_was_cross  = true;
                    s_btn_hold_ticks = 0;
                } else if (s_state == STATE_DONE) {
                    s_state = STATE_WAITING;
                    g_lap_count = 1;
                    s_actual_lap = 0;
                    s_turn_count = 0;
                    s_btn_hold_ticks = 0;
                }
            }
        }

        /*=== 读传感器 ===*/
        pos = sensor_calc_position();

        /*=== 状态机 ===*/
        switch (s_state) {
        case STATE_WAITING:
            motor_set_both(0, 0);
            left = 0; right = 0;
            break;

        case STATE_RUNNING: {
            /* 转弯检测 */
            uint8_t bc = sensor_get_black_count();
            bool is_cross = (bc >= CROSS_BLACK_THRESHOLD);
            if (is_cross && !s_was_cross) {
                s_turn_count++;
                if (s_turn_count >= TURNS_PER_LAP) {
                    s_turn_count = 0;
                    s_actual_lap++;
                }
            }
            s_was_cross = is_cross;

            if (s_actual_lap >= g_lap_count) {
                s_state = STATE_DONE;
                motor_set_both(0, 0);
                left = 0; right = 0;
                break;
            }

            /* P控制 */
            int16_t diff = pos >> 1;            /* ×0.5 */
            int16_t base = 180;
            left  = base + diff;
            right = base - diff;

            if (left  > 700) left  = 700;
            if (left  < -700) left = -700;
            if (right > 700) right = 700;
            if (right < -700) right = -700;
            if (left > -100 && left < 100) left = 0;
            if (right > -100 && right < 100) right = 0;

            motor_set_both(left, right);
            break;
        }

        case STATE_DONE:
            motor_set_both(0, 0);
            left = 0; right = 0;
            break;
        }

        /*=== 每 200ms 遥测 + OLED ===*/
        tick++;
        if (tick >= 40) {
            tick = 0;
            char buf[64]; uint8_t n = 0;
            int16_t v;

            /* 状态 */
            if (s_state == STATE_WAITING)
                { buf[n++]='R';buf[n++]='D';buf[n++]='Y';buf[n++]=' '; }
            else if (s_state == STATE_DONE)
                { buf[n++]='D';buf[n++]='O';buf[n++]='N';buf[n++]=' '; }
            else
                { buf[n++]='R';buf[n++]='U';buf[n++]='N';buf[n++]=' '; }

            /* pos */
            v = pos;
            if (v < 0) { buf[n++]='-'; v=-v; }
            if (v >= 100) buf[n++]='0'+(v/100)%10;
            if (v >= 10)  buf[n++]='0'+(v/10)%10;
            buf[n++]='0'+(v%10); buf[n++]=' ';

            /* left */
            v = left;
            if (v < 0) { buf[n++]='-'; v=-v; }
            if (v >= 100) buf[n++]='0'+(v/100)%10;
            if (v >= 10)  buf[n++]='0'+(v/10)%10;
            buf[n++]='0'+(v%10); buf[n++]=' ';

            /* right */
            v = right;
            if (v < 0) { buf[n++]='-'; v=-v; }
            if (v >= 100) buf[n++]='0'+(v/100)%10;
            if (v >= 10)  buf[n++]='0'+(v/10)%10;
            buf[n++]='0'+(v%10); buf[n++]=' ';

            /* lap */
            buf[n++]='L';buf[n++]=':';
            buf[n++]='0'+s_actual_lap;
            buf[n++]='/';
            buf[n++]='0'+g_lap_count;
            buf[n++]=' ';
            buf[n++]='T';buf[n++]=':';
            buf[n++]='0'+s_turn_count;
            buf[n++]=' ';

            /* 传感器 */
            buf[n++]='[';
            for (uint8_t s=0;s<12;s++)
                buf[n++]=sensor_get_raw(s)?'1':'0';
            buf[n++]=']';
            buf[n++]='\r';buf[n++]='\n';

            for (uint8_t i=0;i<n;i++)
                DL_UART_Main_transmitDataBlocking(PID_UART_INST,(uint8_t)buf[i]);

            /*=== OLED ===*/
            {
                char ob[20];
                if (s_state == STATE_WAITING)
                    oled_show_string(0,0,"STATUS: READY  ");
                else if (s_state == STATE_DONE)
                    oled_show_string(0,0,"STATUS: DONE   ");
                else
                    oled_show_string(0,0,"STATUS: RUNNING");

                ob[0]='L';ob[1]='A';ob[2]='P';ob[3]=':';ob[4]=' ';
                ob[5]='0'+s_actual_lap;ob[6]='/';ob[7]='0'+g_lap_count;ob[8]=0;
                oled_show_string(2,18,ob);

                ob[0]='T';ob[1]='U';ob[2]='R';ob[3]='N';ob[4]=':';ob[5]=' ';
                ob[6]='0'+s_turn_count;ob[7]='/';ob[8]='4';ob[9]=0;
                oled_show_string(4,18,ob);

                uint8_t bc2 = sensor_get_black_count();
                ob[0]='S';ob[1]=':';
                ob[2]='0'+bc2/10;ob[3]='0'+bc2%10;
                ob[4]='/';ob[5]='1';ob[6]='2';ob[7]=0;
                oled_show_string(6,24,ob);
            }
        }

        delay_cycles(CPUCLK_FREQ / 200);
    }
}
