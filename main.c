/**
 * @file    main.c
 * @brief   传感器循迹 + OLED + 按键控制圈数
 */
#include "system.h"
#include "motor.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"
#include "mpu6050.h"

/*===========================================================================
 * 参数
 *===========================================================================*/
#define CROSS_BLACK_THRESHOLD   4       /* >=4 黑 → 转弯 (更灵敏) */
#define TURNS_PER_LAP           4       /* 4 弯 = 1 圈   */
#define BTN_SHORT_MAX           100     /* 短按 <500ms   */
#define BTN_LONG_MIN            200     /* 长按 >=1s     */
#define POWERON_GRACE_TICKS     400     /* 上电保护 2s   */
#define TURN_90_DEG             2000000 /* ~76° 陀螺积分        */
#define TURN_COOLDOWN           100     /* 转弯冷却 500ms        */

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
static int32_t     gyro_angle       = 0;     /* 陀螺仪积分角度 (显示用) */
static int32_t     turn_angle       = 0;     /* 当前弯道累计角度        */
static uint16_t    turn_cooldown    = 0;     /* 转弯冷却计数            */
static uint16_t    done_ticks       = 0;     /* 回正计时                */
static int16_t     last_diff        = 0;     /* 上次 diff, 丢线时用     */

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
    mpu6050_init();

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
                    turn_angle   = 0;
                    turn_cooldown= 200;  /* 启动后 1s 不检测转弯 */
                    gyro_angle   = 0;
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
            /* 传感器转弯检测: 黑线数>=阈值 → 计一弯, 4弯=1圈 */
            {
                uint8_t bc = sensor_get_black_count();
                if (bc >= CROSS_BLACK_THRESHOLD && !s_was_cross && turn_cooldown == 0) {
                    s_turn_count++;
                    s_was_cross = true;
                    turn_cooldown = 60;
                }
                if (bc < (CROSS_BLACK_THRESHOLD - 1)) s_was_cross = false;
                if (turn_cooldown > 0) turn_cooldown--;
            }
            if (s_turn_count >= TURNS_PER_LAP) {
                s_turn_count = 0;
                s_actual_lap++;
            }

            if (s_actual_lap >= g_lap_count) {
                s_state = STATE_DONE;
                done_ticks = 0;
                motor_set_both(0, 0);
                left = 0; right = 0;
                break;
            }

            /* P控制 + 丢线陀螺辅助 */
            int16_t gz_now = mpu6050_read_gyro_z();
            int16_t diff;
            uint8_t bc = sensor_get_black_count();

            if (bc == 0) {
                diff = last_diff;
                if (last_diff > 0) last_diff -= 2;
                else if (last_diff < 0) last_diff += 2;
            } else {
                int16_t gz_now = mpu6050_read_gyro_z();
                diff = pos >> 1;                          /* P=0.5 全程丝滑 */
                last_diff = diff;
            }
            int16_t base = 200;
            left  = base + diff;
            right = base - diff;

            if (left  > 400) left  = 400;     /* 外轮加速 */
            if (left  < 0)   left  = 0;       /* 内轮最多停, 不倒转 */
            if (right > 400) right = 400;
            if (right < 0)   right = 0;
            if (left < 60)   left  = 0;       /* 死区 */
            if (right < 60)  right = 0;

            motor_set_both(left, right);
            break;
        }

        case STATE_DONE:
            done_ticks++;
            if (done_ticks < 120) {
                /* 回正 600ms: 陀螺修正车身角度 */
                int16_t gz_now = mpu6050_read_gyro_z();
                int16_t fix = -(gz_now / 50);
                if (fix > 400) fix = 400;
                if (fix < -400) fix = -400;
                motor_set_both(fix, -fix);
                left = fix; right = -fix;
            } else {
                motor_set_both(0, 0);
                left = 0; right = 0;
            }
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

            /* angle */
            {
                int32_t a = gyro_angle / 262;  /* 近似角度 ×10 */
                buf[n++]='A';buf[n++]=':';
                if (a<0){buf[n++]='-';a=-a;}
                if (a>=1000) buf[n++]='0'+(a/1000)%10;
                if (a>=100)  buf[n++]='0'+(a/100)%10;
                buf[n++]='0'+(a/10)%10;
                buf[n++]='.';
                buf[n++]='0'+(a%10);
                buf[n++]=' ';
            }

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

                /* 第0行: 状态 */
                if (s_state == STATE_WAITING)
                    oled_show_string(0,0,"  READY - PRESS BTN");
                else if (s_state == STATE_DONE)
                    oled_show_string(0,0,"  DONE!  LONG=RESET");
                else
                    oled_show_string(0,0,"  RUNNING...        ");

                /* 第2行: 圈数 (大字, 居中) */
                ob[0]=' ';ob[1]=' ';ob[2]='L';ob[3]='A';ob[4]='P';ob[5]=' ';
                ob[6]='0'+s_actual_lap;ob[7]=' ';ob[8]='/';ob[9]=' ';
                ob[10]='0'+g_lap_count;ob[11]=0;
                oled_show_string(2,24,ob);

                /* 第4行: 弯数 + 角度 */
                ob[0]='T';ob[1]=':';ob[2]='0'+s_turn_count;ob[3]='/';ob[4]='4';
                ob[5]=' ';ob[6]='A';ob[7]=':';
                {
                    int32_t ang = gyro_angle / 262;
                    if (ang<0){ob[8]='-';ang=-ang;}else{ob[8]=' ';}
                    ob[9]='0'+(ang/1000)%10;
                    ob[10]='0'+(ang/100)%10;
                    ob[11]='0'+(ang/10)%10;
                }
                ob[12]=0;
                oled_show_string(4,6,ob);

                /* 第6行: 传感器黑点数 */
                ob[0]='S';ob[1]='E';ob[2]='N';ob[3]=':';
                ob[4]='0'+sensor_get_black_count()/10;
                ob[5]='0'+sensor_get_black_count()%10;
                ob[6]='/';ob[7]='1';ob[8]='2';ob[9]=0;
                oled_show_string(6,30,ob);
            }
        }

        /*=== 陀螺仪积分 ===*/
        {
            int16_t gz = mpu6050_read_gyro_z();
            gyro_angle += gz;
            if (s_state == STATE_RUNNING)
                turn_angle += gz;
        }

        delay_cycles(CPUCLK_FREQ / 200);
    }
}
