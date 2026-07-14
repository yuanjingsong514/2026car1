/**
 * @file    main.c
 * @brief   传感器循迹 + OLED + MPU6050 — 自适应速度丝滑过弯
 */
#include "system.h"
#include "motor.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"
#include "mpu6050.h"

#define POWERON_GRACE_TICKS     400     /* 上电 2s 后自动启动 */

typedef enum {
    STATE_WAITING = 0,
    STATE_RUNNING = 1,
} car_state_t;

static car_state_t s_state          = STATE_WAITING;
static uint16_t    s_poweron_ticks  = 0;
static int16_t     last_pos         = 0;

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

    DL_UART_Main_enableInterrupt(PID_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    oled_init();
    mpu6050_init();

    uint16_t tick = 0;
    int16_t  left = 0, right = 0, pos = 0;

    while (1) {
        /*=== 上电 2s 自动启动 ===*/
        if (s_poweron_ticks < POWERON_GRACE_TICKS)
            s_poweron_ticks++;
        if (s_poweron_ticks == POWERON_GRACE_TICKS && s_state == STATE_WAITING)
            s_state = STATE_RUNNING;

        /*=== 读传感器 ===*/
        pos = sensor_calc_position();

        /*=== 控制 ===*/
        switch (s_state) {
        case STATE_WAITING:
            motor_set_both(0, 0);
            left = 0; right = 0;
            break;

        case STATE_RUNNING: {
            uint8_t bc = sensor_get_black_count();

            if (bc == 0) {
                /* 全白 → 按上次方向丝滑转弯 */
                if (last_pos > 0)
                    { left = 220; right = 80; }
                else
                    { left = 80;  right = 220; }
            } else {
                last_pos = pos;
                int16_t ad = (pos > 0) ? pos : -pos;
                int16_t base;
                if (ad > 200)      base = 160;        /* 大弯降速 */
                else if (ad > 100) base = 180;        /* 中弯微降 */
                else               base = 220;        /* 直线快跑 */

                int16_t diff = pos >> 1;              /* P=0.5 */
                left  = base + diff;
                right = base - diff;

                if (left  > 400) left  = 400;
                if (left  < 0)   left  = 0;
                if (right > 400) right = 400;
                if (right < 0)   right = 0;
                if (left < 60)   left  = 0;
                if (right < 60)  right = 0;
            }
            motor_set_both(left, right);
            break;
        }
        }

        /*=== 每 200ms 遥测 + OLED ===*/
        tick++;
        if (tick >= 40) {
            tick = 0;
            char buf[64]; uint8_t n = 0;

            buf[n++]='R';buf[n++]='U';buf[n++]='N';buf[n++]=' ';

            int16_t v = pos;
            if (v < 0) { buf[n++]='-'; v=-v; }
            if (v >= 100) buf[n++]='0'+(v/100)%10;
            if (v >= 10)  buf[n++]='0'+(v/10)%10;
            buf[n++]='0'+(v%10); buf[n++]=' ';

            v = left;
            if (v < 0) { buf[n++]='-'; v=-v; }
            if (v >= 100) buf[n++]='0'+(v/100)%10;
            if (v >= 10)  buf[n++]='0'+(v/10)%10;
            buf[n++]='0'+(v%10); buf[n++]=' ';

            v = right;
            if (v < 0) { buf[n++]='-'; v=-v; }
            if (v >= 100) buf[n++]='0'+(v/100)%10;
            if (v >= 10)  buf[n++]='0'+(v/10)%10;
            buf[n++]='0'+(v%10); buf[n++]=' ';

            int16_t gz = mpu6050_read_gyro_z();
            int16_t dps = gz / 131;
            buf[n++]='G';buf[n++]=':';
            if (dps<0){buf[n++]='-';dps=-dps;}
            if (dps>=100) buf[n++]='0'+(dps/100)%10;
            if (dps>=10)  buf[n++]='0'+(dps/10)%10;
            buf[n++]='0'+(dps%10); buf[n++]=' ';

            buf[n++]='[';
            for (uint8_t s=0;s<12;s++)
                buf[n++]=sensor_get_raw(s)?'1':'0';
            buf[n++]=']';
            buf[n++]='\r';buf[n++]='\n';

            for (uint8_t i=0;i<n;i++)
                DL_UART_Main_transmitDataBlocking(PID_UART_INST,(uint8_t)buf[i]);

            /*=== OLED ===*/
            oled_show_string(0,0,"  RUNNING...        ");

            char ob[20];
            ob[0]='S';ob[1]='P';ob[2]='D';ob[3]=':';
            ob[4]='0'+(left/100)%10;ob[5]='0'+(left/10)%10;ob[6]='0'+left%10;
            ob[7]=' ';ob[8]=' ';ob[9]=' ';ob[10]=0;
            oled_show_string(2,18,ob);

            int16_t gz2 = mpu6050_read_gyro_z();
            int16_t d = gz2 / 131;
            ob[0]='G';ob[1]=':';
            if (d<0){ob[2]='-';d=-d;}else{ob[2]=' ';}
            ob[3]='0'+(d/100)%10;ob[4]='0'+(d/10)%10;ob[5]='0'+d%10;ob[6]=0;
            oled_show_string(4,18,ob);

            uint8_t bc2 = sensor_get_black_count();
            ob[0]='S';ob[1]='E';ob[2]='N';ob[3]=':';
            ob[4]='0'+bc2/10;ob[5]='0'+bc2%10;
            ob[6]='/';ob[7]='1';ob[8]='2';ob[9]=0;
            oled_show_string(6,24,ob);
        }

        delay_cycles(CPUCLK_FREQ / 200);
    }
}
