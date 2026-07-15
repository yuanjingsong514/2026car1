/**
 * @file    main.c
 * @brief   循迹小车 — 按键设定圈数 (1~5), 编码器计圈, OLED 显示
 *
 * 操作流程:
 *  上电 → SETUP: 短按 PB16 切圈数 1~5, 长按 1s→标定模式
 *        → RUNNING: 编码器累计里程, 达到一圈自动计圈
 *        → DONE: 到达目标圈数停车
 *
 * 标定模式 (CALIBRATE):
 *  小车正常循迹行驶, OLED 实时显示编码器脉冲数
 *  跑完一圈后按 PB16 保存 → 回到 SETUP (值写入 LAP_ENC_PULSES 宏)
 *
 * 计圈原理:
 *  每 5ms 读左右编码器增量, 累加绝对值得到总里程
 *  总里程 >= LAP_ENC_PULSES * (当前圈+1) → 计一圈
 */

#include "system.h"
#include "motor.h"
#include "sensor.h"
#include "uart_pid.h"
#include "oled.h"
#include "mpu6050.h"
#include "button.h"

/*===========================================================================
 * 配置
 *===========================================================================*/
#define POWERON_GRACE_MS        2000    /* 上电稳定时间 (ms)              */
#define SETUP_IDLE_MS           3000    /* SETUP 无操作自动开始 (ms)       */
#define BTN_LONG_PRESS_MS       1000    /* 长按阈值 (ms)                   */

/* ★ 一圈的编码器脉冲数 — 需要通过标定确定!
 *   标定方法: 长按按键进入 CALIBRATE 模式, 跑一圈, 按按键保存
 *   MG513 电机 330PPR, 轮径约 65mm, 一圈轨道约 2~5 米
 *   大致范围: 1000~10000, 默认 5000 仅作占位               */
#define LAP_ENC_DEFAULT         5000

/*===========================================================================
 * 速度控制 — 弯道动态降速
 *
 *   |pos| ≤ CURVE_MILD   → 直道全速 (SPEED_STRAIGHT)
 *   CURVE_MILD ~ SHARP   → 线性过渡
 *   |pos| ≥ CURVE_SHARP  → 急弯低速 (SPEED_CURVE)
 *
 *   例: |pos|=250 → speed = 400 - (250-150)*(400-120)/(350-150) = 260
 *===========================================================================*/
#define SPEED_STRAIGHT          400     /* 直道高速 PWM (原200→提升一倍)  */
#define SPEED_CURVE             120     /* 急弯低速 PWM                    */
#define PWM_MAX                 600     /* 最大 PWM 限幅 (原300)           */
#define PWM_MIN                 60      /* 最小 PWM 限幅                   */
#define CURVE_MILD              150     /* |pos| 阈值: 直道→缓弯           */
#define CURVE_SHARP             350     /* |pos| 阈值: 缓弯→急弯           */
#define TRACK_KP_NUM            3       /* P 控制: diff = pos*3>>3 = *0.375*/
#define TRACK_KP_SHIFT          3

/*===========================================================================
 * 状态机
 *===========================================================================*/
typedef enum {
    STATE_SETUP     = 0,   /* 圈数设定                              */
    STATE_CALIBRATE = 1,   /* 标定模式 (测一圈编码器脉冲数)         */
    STATE_RUNNING   = 2,   /* 行驶中 + 计圈                         */
    STATE_DONE      = 3,   /* 完成, 停车                            */
} car_state_t;

static car_state_t s_state         = STATE_SETUP;
static uint8_t     s_target_laps   = 1;       /* 目标圈数 (1~5)      */
static uint8_t     s_current_lap   = 0;       /* 当前已完成圈数      */
static uint16_t    s_setup_idle    = 0;       /* SETUP 空闲计数 (5ms) */
static uint16_t    s_poweron_ms    = 0;       /* 上电计时 (ms)       */
static uint16_t    s_cycle_count   = 0;       /* 200ms 周期计数      */
static int16_t     last_pos        = 0;

/* 编码器里程计 */
static int32_t     s_enc_prev_l    = 0;       /* 上次左编码器值      */
static int32_t     s_enc_prev_r    = 0;       /* 上次右编码器值      */
static int32_t     s_total_enc     = 0;       /* 累计编码器脉冲 (绝对值) */
static int32_t     s_lap_enc       = LAP_ENC_DEFAULT;  /* 一圈脉冲数 (可标定) */

/* 按键长按检测 */
static uint16_t    s_btn_down_ms   = 0;       /* 按键持续按下时间 (ms)*/

/*===========================================================================
 * UART 中断
 *===========================================================================*/
void UART1_IRQHandler(void)
{
    if (DL_UART_Main_getPendingInterrupt(PID_UART_INST) == DL_UART_MAIN_IIDX_RX) {
        sensor_feed_byte(DL_UART_Main_receiveData(PID_UART_INST));
    }
}

/*===========================================================================
 * 格式化 — 圈数
 *===========================================================================*/
static uint8_t fmt_lap(char *buf, uint8_t cur, uint8_t target)
{
    buf[0]='L';buf[1]='A';buf[2]='P';buf[3]=' ';
    buf[4]='0'+cur;buf[5]='/';buf[6]='0'+target;buf[7]=0;
    return 7;
}

/*===========================================================================
 * 格式化 — 5 位数字 (右对齐, ' ' 填充)
 *===========================================================================*/
static void fmt_5d(char *buf, int32_t val)
{
    if (val < 0) val = 0;
    if (val > 99999) val = 99999;
    buf[0] = (val >= 10000) ? '0' + (val / 10000) % 10 : ' ';
    buf[1] = (val >= 1000)  ? '0' + (val / 1000)  % 10 : ' ';
    buf[2] = (val >= 100)   ? '0' + (val / 100)   % 10 : ' ';
    buf[3] = (val >= 10)    ? '0' + (val / 10)    % 10 : ' ';
    buf[4] = '0' + (val % 10);
    buf[5] = 0;
}

/*===========================================================================
 * 编码器增量读取 — 每 5ms 调用, 累加绝对里程
 *===========================================================================*/
static void enc_update(void)
{
    int32_t cur_l = g_enc_left_count;
    int32_t cur_r = g_enc_right_count;
    int32_t dl = cur_l - s_enc_prev_l;
    int32_t dr = cur_r - s_enc_prev_r;

    s_enc_prev_l = cur_l;
    s_enc_prev_r = cur_r;

    /* 绝对值累加 (前进和后退都算里程) */
    if (dl < 0) dl = -dl;
    if (dr < 0) dr = -dr;
    s_total_enc += (dl + dr) / 2;
}

/*===========================================================================
 * 弯道动态速度 — 根据 |position| 分段线性调整基础速度
 *
 *   直道 (|pos|≤150) → SPEED_STRAIGHT (400)
 *   缓弯 (150~350)   → 线性过渡
 *   急弯 (|pos|≥350) → SPEED_CURVE (120)
 *===========================================================================*/
static int16_t calc_speed(int16_t position)
{
    int16_t abs_pos = (position < 0) ? -position : position;

    if (abs_pos <= CURVE_MILD) {
        return SPEED_STRAIGHT;
    } else if (abs_pos >= CURVE_SHARP) {
        return SPEED_CURVE;
    } else {
        int16_t frac = (int16_t)(((int32_t)(abs_pos - CURVE_MILD)
                                * (SPEED_STRAIGHT - SPEED_CURVE))
                               / (CURVE_SHARP - CURVE_MILD));
        return SPEED_STRAIGHT - frac;
    }
}

/*===========================================================================
 * 循迹控制 (P 控制 + 弯道动态降速) — CALIBRATE 和 RUNNING 共用
 * 输入 pos, 输出 left/right PWM
 *===========================================================================*/
static void track_control(int16_t pos, int16_t *left, int16_t *right)
{
    int16_t base  = calc_speed(pos);
    int16_t diff  = (int16_t)(((int32_t)pos * TRACK_KP_NUM) >> TRACK_KP_SHIFT);

    *left  = base + diff;
    *right = base - diff;

    if (*left  > PWM_MAX)  *left  = PWM_MAX;
    if (*left  < PWM_MIN)  *left  = PWM_MIN;
    if (*right > PWM_MAX)  *right = PWM_MAX;
    if (*right < PWM_MIN)  *right = PWM_MIN;
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();
    motor_start();
    sensor_init();
    button_init();
    encoder_interrupt_init();           /* ★ 使能编码器中断 */

    DL_UART_Main_enableInterrupt(PID_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(PID_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_UART_INST_INT_IRQN);

    oled_init();
    mpu6050_init();

    int16_t left = 0, right = 0, pos = 0;

    while (1) {
        /*=== 按键 ===*/
        bool btn_press = button_check_press();
        bool btn_down  = button_is_down();

        /* 长按计时 */
        if (btn_down) {
            s_btn_down_ms += 5;
        } else {
            s_btn_down_ms = 0;
        }
        bool btn_long = (s_btn_down_ms >= BTN_LONG_PRESS_MS);

        /*=== 上电等待 ===*/
        if (s_poweron_ms < POWERON_GRACE_MS) {
            s_poweron_ms += 5;
        }

        /*=== 读传感器 ===*/
        pos = sensor_calc_position();

        /*=== 读编码器 ===*/
        enc_update();

        /*===================================================================
         * 状态机
         *===================================================================*/
        switch (s_state) {

        /*--- 圈数设定 ---*/
        case STATE_SETUP:
            motor_set_both(0, 0);
            left = 0; right = 0;

            /* 长按 1 秒 → 进入标定模式 */
            if (btn_long) {
                s_state      = STATE_CALIBRATE;
                s_total_enc  = 0;
                s_enc_prev_l = g_enc_left_count;
                s_enc_prev_r = g_enc_right_count;
                s_btn_down_ms = 0;
                last_pos     = 0;
                break;
            }

            /* 短按 → 切换目标圈数 */
            if (btn_press) {
                s_target_laps++;
                if (s_target_laps > 5) s_target_laps = 1;
                s_setup_idle = 0;
            } else {
                s_setup_idle++;
            }

            /* 3 秒无操作 → 自动开始 */
            if (s_setup_idle >= (SETUP_IDLE_MS / 5) && s_poweron_ms >= POWERON_GRACE_MS) {
                s_state       = STATE_RUNNING;
                s_current_lap = 0;
                s_total_enc   = 0;
                s_enc_prev_l  = g_enc_left_count;
                s_enc_prev_r  = g_enc_right_count;
                last_pos      = 0;
            }
            break;

        /*--- 标定模式 (测一圈的编码器脉冲数) ---*/
        case STATE_CALIBRATE: {
            /* 正常循迹行驶 */
            if (sensor_get_black_count() == 0)
                pos = last_pos;
            else
                last_pos = pos;

            track_control(pos, &left, &right);
            motor_set_both(left, right);

            /* 按键按下 → 保存当前编码器值为一圈距离, 回 SETUP */
            if (btn_press) {
                s_lap_enc    = s_total_enc;
                if (s_lap_enc < 100) s_lap_enc = LAP_ENC_DEFAULT; /* 防止误触 */
                s_state      = STATE_SETUP;
                s_setup_idle = 0;
                motor_set_both(0, 0);
                left = 0; right = 0;
            }
            break;
        }

        /*--- 行驶中 ---*/
        case STATE_RUNNING:
            if (sensor_get_black_count() == 0)
                pos = last_pos;
            else
                last_pos = pos;

            track_control(pos, &left, &right);
            motor_set_both(left, right);

            /* ★ 编码器计圈: 累计脉冲 >= 一圈脉冲 × (当前圈+1) */
            if (s_total_enc >= s_lap_enc * (int32_t)(s_current_lap + 1)) {
                s_current_lap++;
                if (s_current_lap >= s_target_laps) {
                    motor_set_both(0, 0);
                    left = 0; right = 0;
                    s_state = STATE_DONE;
                }
            }
            break;

        /*--- 完成 ---*/
        case STATE_DONE:
            motor_set_both(0, 0);
            left = 0; right = 0;
            break;
        }

        /*===================================================================
         * 每 200ms: 遥测 + OLED
         *===================================================================*/
        s_cycle_count++;
        if (s_cycle_count >= 40) {
            s_cycle_count = 0;
            char buf[64]; uint8_t n = 0;

            /*--- 串口遥测 ---*/
            switch (s_state) {
            case STATE_SETUP:
                buf[n++]='S';buf[n++]='E';buf[n++]='T';buf[n++]=' ';
                buf[n++]='L';buf[n++]=':';buf[n++]='0'+s_target_laps;
                buf[n++]=' ';buf[n++]='E';buf[n++]='N';buf[n++]='C';buf[n++]=':';
                {   int32_t v = s_lap_enc;
                    if (v>=10000) buf[n++]='0'+(v/10000)%10;
                    if (v>=1000)  buf[n++]='0'+(v/1000)%10;
                    if (v>=100)   buf[n++]='0'+(v/100)%10;
                    if (v>=10)    buf[n++]='0'+(v/10)%10;
                    buf[n++]='0'+(v%10);
                }
                buf[n++]='\r';buf[n++]='\n';
                break;

            case STATE_CALIBRATE:
                buf[n++]='C';buf[n++]='A';buf[n++]='L';buf[n++]=' ';
                {   int32_t v = s_total_enc;
                    if (v>=10000) buf[n++]='0'+(v/10000)%10;
                    if (v>=1000)  buf[n++]='0'+(v/1000)%10;
                    if (v>=100)   buf[n++]='0'+(v/100)%10;
                    if (v>=10)    buf[n++]='0'+(v/10)%10;
                    buf[n++]='0'+(v%10);
                }
                buf[n++]='\r';buf[n++]='\n';
                break;

            case STATE_RUNNING: {
                buf[n++]='R';buf[n++]='U';buf[n++]='N';buf[n++]=' ';
                {   int16_t v=pos;if(v<0){buf[n++]='-';v=-v;}
                    if(v>=100)buf[n++]='0'+(v/100)%10;
                    if(v>=10)buf[n++]='0'+(v/10)%10;
                    buf[n++]='0'+(v%10);buf[n++]=' ';
                }
                buf[n++]='L';buf[n++]=':';buf[n++]='0'+s_current_lap;
                buf[n++]='/';buf[n++]='0'+s_target_laps;
                buf[n++]=' ';buf[n++]='E';buf[n++]=':';
                {   int32_t v=s_total_enc;
                    if(v>=10000)buf[n++]='0'+(v/10000)%10;
                    if(v>=1000)buf[n++]='0'+(v/1000)%10;
                    if(v>=100)buf[n++]='0'+(v/100)%10;
                    if(v>=10)buf[n++]='0'+(v/10)%10;
                    buf[n++]='0'+(v%10);
                }
                buf[n++]='\r';buf[n++]='\n';
                break;
            }

            case STATE_DONE:
                buf[n++]='D';buf[n++]='O';buf[n++]='N';buf[n++]='E';
                buf[n++]='\r';buf[n++]='\n';
                break;
            }

            for (uint8_t i = 0; i < n; i++)
                DL_UART_Main_transmitDataBlocking(PID_UART_INST, (uint8_t)buf[i]);

            /*--- OLED 显示 ---*/
            char ob[22];
            switch (s_state) {

            case STATE_SETUP: {
                oled_show_string(0, 0, " SET LAPS         ");
                /* 大字圈数 */
                ob[0]=' ';ob[1]=' ';ob[2]=' ';ob[3]=' ';
                ob[4]='0'+s_target_laps;ob[5]=' ';ob[6]=' ';ob[7]=' ';
                ob[8]=' ';ob[9]=' ';ob[10]=0;
                oled_show_string(2, 30, ob);
                oled_show_string(4, 0, " SHORT:1-5        ");
                oled_show_string(6, 0, " HOLD:CALIBRATE   ");
                break;
            }

            case STATE_CALIBRATE: {
                oled_show_string(0, 0, " CALIBRATE        ");
                oled_show_string(2, 0, " ENC:             ");
                fmt_5d(ob, s_total_enc);
                oled_show_string(2, 36, ob);
                oled_show_string(4, 0, " RUN 1 LAP        ");
                oled_show_string(6, 0, " PRESS BTN:SAVE   ");
                break;
            }

            case STATE_RUNNING: {
                oled_show_string(0, 0, " RUNNING          ");
                fmt_lap(ob, s_current_lap, s_target_laps);
                oled_show_string(2, 18, ob);

                /* 速度 */
                ob[0]='S';ob[1]='P';ob[2]='D';ob[3]=':';
                ob[4]='0'+(left/100)%10;ob[5]='0'+(left/10)%10;ob[6]='0'+left%10;
                ob[7]=' ';ob[8]=' ';ob[9]=' ';ob[10]=0;
                oled_show_string(4, 18, ob);

                /* 编码器里程 */
                ob[0]='E';ob[1]='N';ob[2]='C';ob[3]=':';
                fmt_5d(ob+4, s_total_enc);
                ob[9]=' ';ob[10]=0;
                oled_show_string(6, 0, ob);
                break;
            }

            case STATE_DONE: {
                oled_show_string(0, 0, " ===========      ");
                oled_show_string(2, 18, " DONE!           ");
                fmt_lap(ob, s_current_lap, s_target_laps);
                oled_show_string(4, 18, ob);
                oled_show_string(6, 0, " RESET TO RESTART ");
                break;
            }
            }
        }

        /*=== 5ms 延时 ===*/
        delay_cycles(CPUCLK_FREQ / 200);
    }
}
