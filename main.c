/**
 * @file    main.c
 * @brief   陀螺仪航向保持闭环验证 — 看电机是否随 yaw 反应
 *
 *   验证目的: 把 MPU6050 的 yaw 接进电机闭环, 确认:
 *     1) 陀螺仪数据真的能驱动电机
 *     2) 方向是否正确 (车偏了能拉回 vs 越来越偏)
 *
 *   交互 (与丝滑循迹版一致):
 *     MENU  : 车不动。长按 PB16 >=1s 进 RUN (锁定当前航向 yaw=0)
 *     RUN   : 航向保持闭环。长按 PB16 >=2s 停车回 MENU
 *
 *   闭环 (每 5ms):
 *     err   = 0 - yaw            (centidegree; yaw>0 车逆时针偏)
 *     diff  = err * Kp           (纯 P, 先不加 D)
 *     diff  限幅 [-DIFF_MAX, +DIFF_MAX]
 *     left  = BASE_SPEED - diff   (顺时针偏 err>0 -> 左慢)
 *     right = BASE_SPEED + diff   (顺时针偏 err>0 -> 右快 -> 逆时针回正)
 *
 *   ★ 方向 (按 memory 记录, 待实测确认):
 *     err>0 (yaw<0 车顺时针偏) -> 需逆时针回正 -> 左慢右快
 *     (2026-07-19 悬空实测修正: 原代码写反成左快右慢=正反馈, 已翻)
 *
 *   ★ 安全 (首次验证):
 *     BASE_SPEED=80, DIFF_MAX=40 -> 左右轮永远在 [40,120] 区间,
 *     恒向前低速, 不会反转冲飞; 即便方向反了也只是慢慢转圈。
 *
 *   OLED:
 *     page0: ST:MENU/RUN  T:xxxxx  (目标航向)
 *     page2: Y:xxxxxx               (当前 yaw)
 *     page4: D:xxxx L:xxx R:xxx     (差速 / 左右 PWM)
 *     page6: 提示
 */

#include "system.h"
#include "motor.h"
#include "oled.h"
#include "mpu6050.h"
#include "button.h"

/*===========================================================================
 * 配置
 *===========================================================================*/
#define BTN_HOLD_START_TICKS    200     /* MENU->RUN 长按 >=1s (200x5ms)   */
#define BTN_HOLD_STOP_TICKS     400     /* RUN->MENU 长按 >=2s (400x5ms)   */

#define BASE_SPEED              110     /* 基础前进速度 (原 80, 提速验证)   */
#define DIFF_MAX                40      /* 差速限幅 (防方向反了猛转)        */

/* Yaw PD 控制 (整数移位, 治 S 形振荡)
 *   p = (err      * YKP_NUM) >> YKP_SHIFT   →  Kp = 1/8 = 0.125
 *   d = ((err-el) * YKD_NUM) >> YKD_SHIFT   →  Kd = 3/8 = 0.375 (阻尼, 抑制过冲)
 *   err=200(2度) → p=25, 限到 DIFF_MAX=40
 *
 *   ★ 关键: 取消硬死区(原 YAW_DEADBAND), 改连续控制。
 *     硬死区会让 diff 在阈值处突跳 → 自激极限环振荡(S形)。
 *     小 err 自然产生小 diff, 连续平滑, 不跳变。
 *   ★ 2026-07-20: 死区改平滑过渡后仍有小幅频繁抖 → 判为 Kp 略超临界,
 *     Kp 0.25→0.125 减半降环增益压振荡 (单变量验证)。 */
#define YKP_NUM                 1
#define YKP_SHIFT               3       /* Kp = 0.125 (原 0.25, 减半治小幅振荡) */
#define YKD_NUM                 3
#define YKD_SHIFT               3       /* Kd = 0.375 (D 阻尼)              */

/* 输出低通 (一阶 IIR, 平滑电机指令, 防每帧突变冲击)
 *   diff_smooth += (diff - diff_smooth) * SMOOTH_NUM / 2^SMOOTH_SHIFT
 *   alpha = 3/8 = 0.375 (约 2~3 帧收敛, 既平滑又不拖沓) */
#define SMOOTH_NUM              3
#define SMOOTH_SHIFT            3

/* 软输出死区 (平滑过渡版, 治 0 附近左右摆极限环):
 *   旧版硬切零: |out|<DB 突变归零 → diff 在阈值处突跳
 *              → 0 附近"偏一点不纠→出死区猛纠→过冲→反向"自激振荡
 *   新版平滑:   |out|>DB 扣死区宽度, |out|<DB 归零 → 连续无跳变 */
#define DIFF_OUT_DB             4

/*===========================================================================
 * 缓冲 / 工具
 *===========================================================================*/
static char g_ob[22];

/* PD 闭环状态 (跨帧保持, 进 RUN 时清零) */
static int32_t s_last_err    = 0;       /* 上一帧 err (D 项用)              */
static int32_t s_diff_smooth = 0;       /* 输出低通后的 diff                */

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

static uint8_t fmt_i16(char *buf, int16_t val)
{
    uint8_t i = 0;
    int16_t v = val;
    if (v < 0) { buf[i++] = '-'; v = (int16_t)(-v); }
    else       { buf[i++] = ' '; }
    if (v >= 1000) buf[i++] = (char)('0' + (v / 1000) % 10);
    else           buf[i++] = ' ';
    if (v >= 100)  buf[i++] = (char)('0' + (v / 100)  % 10);
    else           buf[i++] = ' ';
    if (v >= 10)   buf[i++] = (char)('0' + (v / 10)   % 10);
    else           buf[i++] = ' ';
    buf[i++] = (char)('0' + (v % 10));
    return i;
}

static uint8_t fmt_i32(char *buf, int32_t val)
{
    uint8_t i = 0;
    int32_t v = val;
    if (v < 0) { buf[i++] = '-'; v = -v; }
    else       { buf[i++] = ' '; }
    if (v >= 100000) buf[i++] = (char)('0' + (v / 100000) % 10);
    else             buf[i++] = ' ';
    if (v >= 10000)  buf[i++] = (char)('0' + (v / 10000)  % 10);
    else             buf[i++] = ' ';
    if (v >= 1000)   buf[i++] = (char)('0' + (v / 1000)   % 10);
    else             buf[i++] = ' ';
    if (v >= 100)    buf[i++] = (char)('0' + (v / 100)    % 10);
    else             buf[i++] = ' ';
    if (v >= 10)     buf[i++] = (char)('0' + (v / 10)     % 10);
    else             buf[i++] = ' ';
    buf[i++] = (char)('0' + (v % 10));
    return i;
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    SYSCFG_DL_init();
    motor_start();
    oled_init();
    button_init();

    oled_show_string(0, 0, " YAW HOLD TEST   ");
    oled_show_string(2, 0, " KEEP STILL...   ");
    oled_show_string(4, 0, " CALIBRATING     ");
    oled_show_string(6, 0, "                 ");

    mpu6050_init();              /* 阻塞校准 ~1s, 须静止 */
    mpu6050_reset_yaw();         /* 清零起步 */

    /* MENU 首屏 */
    oled_show_string(0, 0, " MENU HOLD=GO    ");
    oled_show_string(2, 0, " Y:              ");
    oled_show_string(4, 0, " HOLD 1s TO RUN  ");
    oled_show_string(6, 0, " MPU OK          ");

    uint8_t  phase      = 0;     /* 0=MENU, 1=RUN                    */
    uint16_t hold_ticks = 0;
    uint16_t disp_tick  = 0;

    /* 闭环遥测 (OLED 显示用) */
    int32_t  cur_yaw  = 0;
    int32_t  cur_diff = 0;
    int16_t  cur_left = 0;
    int16_t  cur_right= 0;

    while (1) {
        delay_cycles(CPUCLK_FREQ / 200);   /* 5ms 节拍 */

        /* ★ yaw 积分始终更新 (MENU/RUN 都更, 方便 MENU 态看 yaw) */
        mpu6050_yaw_update();

        bool down = button_is_down();

        if (phase == 0) {
            /*=== MENU: 车不动 ===*/
            motor_set_both(0, 0);

            if (down) {
                if (++hold_ticks >= BTN_HOLD_START_TICKS) {
                    /* 进 RUN: 锁定当前航向 (yaw 清零作目标)
                     *   同时清 PD 状态, 防上次残留/首帧 D 冲击 */
                    mpu6050_reset_yaw();
                    s_last_err    = 0;
                    s_diff_smooth = 0;
                    cur_yaw   = 0;
                    cur_diff  = 0;
                    cur_left  = 0;
                    cur_right = 0;
                    phase      = 1;
                    hold_ticks = 0;
                    disp_tick  = 0;
                }
            } else {
                hold_ticks = 0;
            }
        } else {
            /*=== RUN: 航向保持 PD 闭环 + 输出低通 ===*/
            cur_yaw = mpu6050_get_yaw();
            int32_t err = 0 - cur_yaw;                /* 目标=0 */

            /* P + D (连续控制, 无硬死区 → 不产生极限环) */
            int32_t p = (err >> YKP_SHIFT) * YKP_NUM;             /* Kp=0.25 */
            int32_t d = (((err - s_last_err) * YKD_NUM) >> YKD_SHIFT); /* Kd=0.375 */
            s_last_err = err;
            int32_t diff = clamp_i32(p + d, -DIFF_MAX, DIFF_MAX);

            /* 输出低通 (一阶 IIR) */
            s_diff_smooth += ((diff - s_diff_smooth) * SMOOTH_NUM) >> SMOOTH_SHIFT;

            /* 软输出死区 (平滑过渡, 不突跳 → 断极限环)
             *   |out|>DB: 扣死区宽度 (线性连续, 无跳变)
             *   |out|<DB: 归零 (防极小 diff 微颤) */
            int32_t out = s_diff_smooth;
            if (out > DIFF_OUT_DB)       out -= DIFF_OUT_DB;
            else if (out < -DIFF_OUT_DB) out += DIFF_OUT_DB;
            else                         out = 0;

            /* err>0 (yaw<0 车顺时针偏) -> 左慢右快 -> 逆时针回正 */
            cur_left  = (int16_t)(BASE_SPEED - out);
            cur_right = (int16_t)(BASE_SPEED + out);
            cur_diff  = out;

            motor_set_both(cur_left, cur_right);

            /* 长按 >=2s 停车回 MENU */
            if (down) {
                if (++hold_ticks >= BTN_HOLD_STOP_TICKS) {
                    motor_set_both(0, 0);
                    phase      = 0;
                    hold_ticks = 0;
                    oled_show_string(0, 0, " MENU HOLD=GO    ");
                    oled_show_string(4, 0, " HOLD 1s TO RUN  ");
                    oled_show_string(6, 0, " STOPPED         ");
                }
            } else {
                hold_ticks = 0;
            }
        }

        /*=== OLED: 每 200ms ===*/
        if (++disp_tick >= 40) {
            disp_tick = 0;

            /* page0: 状态 + 目标 */
            if (phase == 0) {
                oled_show_string(0, 0, " MENU T:     0   ");
            } else {
                oled_show_string(0, 0, " RUN  T:     0   ");
            }

            /* page2: 当前 yaw */
            g_ob[0]='Y'; g_ob[1]=':';
            (void)fmt_i32(g_ob + 2, mpu6050_get_yaw());
            g_ob[8]=' '; g_ob[9]=' '; g_ob[10]=' '; g_ob[11]=' ';
            g_ob[12]=' '; g_ob[13]=' '; g_ob[14]=' '; g_ob[15]=' ';
            g_ob[16]=0;
            oled_show_string(2, 0, g_ob);

            /* page4: 差速 + 左右 PWM (RUN 态有意义) */
            g_ob[0]='D'; g_ob[1]=':';
            (void)fmt_i16(g_ob + 2, (int16_t)cur_diff);
            g_ob[7]=' ';
            g_ob[8]='L'; g_ob[9]=':';
            (void)fmt_i16(g_ob + 10, cur_left);
            g_ob[15]=' '; g_ob[16]=0;
            oled_show_string(4, 0, g_ob);

            /* page6: 右 PWM + 提示 */
            g_ob[0]='R'; g_ob[1]=':';
            (void)fmt_i16(g_ob + 2, cur_right);
            g_ob[7]=' '; g_ob[8]=' '; g_ob[9]=' '; g_ob[10]=' ';
            g_ob[11]=' '; g_ob[12]=' '; g_ob[13]=' '; g_ob[14]=' ';
            g_ob[15]=' '; g_ob[16]=0;
            oled_show_string(6, 0, g_ob);
        }
    }
}