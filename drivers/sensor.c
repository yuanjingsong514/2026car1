/**
 * @file    sensor.c
 * @brief   12路灰度传感器 — UART协议 (对齐参考 UART\uart_echo)
 *
 * UART1, PB7=RX (传感器), PB6=TX (遥测)
 * 协议: '#' + 12字节('0'=白/'1'=黑) + '!'
 * 传感器主动发送, 每帧14字节
 */

#include "sensor.h"

static volatile uint8_t g_binary[12];   /* 0=白 1=黑 */
static volatile uint8_t g_ready = 0;    /* 新数据就绪 */
/* ★ 新帧标志：ISR 收到完整帧时置 1，sensor_consume_new_frame() 读走后清 0。
 * 与 g_ready 分开是因为 g_ready 被 sensor_calc_position() 消费掉了，
 * 而 main.c 的 D 项需要独立判断"这一 tick 到底有没有新数据"——主循环
 * 200Hz 远快于传感器帧率，不区分就会把同一帧当成多帧，D 项算出的
 * 差分大部分 tick 是 0、偶尔一个大跳变，是脉冲噪声而不是导数。 */
static volatile uint8_t g_new_frame = 0;
static int16_t  g_last_position;        /* 上次位置 */

static uint8_t s_buf[12];
static uint8_t s_idx = 0;
static uint8_t s_rx   = 0;  /* 0=等'#' 1=收数据 */

/*===========================================================================
 * 诊断计数器 (非 static, 调试器按符号直接看) — 排查"传感器收没收到数据"
 *   g_rx_byte_total  : ISR 进来的字节总数 (不管对错, 只要中断触发就+1)
 *   g_rx_last_byte   : 最近一次收到的原始字节
 *   g_rx_frame_ok    : 帧头#+12位+! 全对上、成功解析的帧数 (在涨=协议对)
 *   g_rx_frame_fail  : 找到帧头后中途出错 (非0/1字符或帧尾不对)
 * 全白不变化时, 看这四个值定位故障层:
 *   byte_total=0     → 中断没触发 → 接线/波特率/UART未使能
 *   byte_total>0 但 frame_ok=0 → 收到字节但解析失败 → 波特率偏差或协议不符
 *   frame_ok 在涨但灰度全白 → 极性/显示问题 (少见)
 *===========================================================================*/
volatile uint32_t g_rx_byte_total = 0;
volatile uint8_t  g_rx_last_byte  = 0;
volatile uint32_t g_rx_frame_ok   = 0;
volatile uint32_t g_rx_frame_fail = 0;

/*===========================================================================
 * 喂一个字节给传感器解析器 — 由 UART ISR 调用
 *   '#'..12位..'!' 协议：收到 '!' 时把 12 位二值化后写 g_binary。
 *===========================================================================*/
void sensor_feed_byte(uint8_t b)
{
    g_rx_byte_total++;
    g_rx_last_byte = b;

    if (!s_rx) {
        if (b == '#') { s_rx = 1; s_idx = 0; }
        return;
    }

    if (b == '!') {
        for (uint8_t i = 0; i < 12; i++)
            g_binary[i] = (s_buf[i] == '1') ? 1 : 0;
        /* ★ 屏蔽最外侧 4 路（0、1、10、11），只用中间 8 路（2~9）。
         * 新模块外侧探头噪声大/安装不可靠，强制清零让下游所有逻辑
         *   （位置质心、black_count、A点横线检测）自动只看中间 8 路。
         * 中间 2~9 关于中心 5.5 仍完全对称，位置算法无需任何改动。 */
        g_binary[0] = 0;
        g_binary[1] = 0;
        g_binary[10] = 0;
        g_binary[11] = 0;
        g_ready = 1;
        g_new_frame = 1;   /* ★ 供 main.c D 项判断"本 tick 是否有新数据" */
        g_rx_frame_ok++;
        s_rx = 0;
        return;
    }

    if ((b == '0' || b == '1') && s_idx < 12)
        s_buf[s_idx++] = b;
    else {
        g_rx_frame_fail++;
        s_rx = 0;
    }
}

/*===========================================================================
 * 初始化
 *===========================================================================*/
void sensor_init(void)
{
    uint8_t i;
    for (i = 0; i < 12; i++) g_binary[i] = 0;
    g_ready = 0;
    s_rx    = 0;
    s_idx   = 0;
}

/*===========================================================================
 * 计算黑线位置 — 加权求和 (对齐 STM32 tracker.c)
 *
 * 权重: S0=-6 ... S5=-1 | S6=+1 ... S11=+6
 * 仅 g_binary[i]==1 (黑) 的传感器计入
 *===========================================================================*/
int16_t sensor_calc_position(void)
{
    static const int8_t w[12] = {-6,-5,-4,-3,-2,-1, 1,2,3,4,5,6};
    int16_t sum = 0;
    int16_t pos;
    uint8_t i;

    if (!g_ready) return sensor_get_last_position();
    g_ready = 0;

    /* 丢线检测: 12 路全白 → 返回 LOST, 交由上层(line_track)决定如何兜底 */
    if (sensor_get_black_count() == 0) {
        g_last_position = SENSOR_POSITION_LOST;
        return SENSOR_POSITION_LOST;
    }

    for (i = 0; i < 12; i++) {
        if (g_binary[i]) sum += w[i];
    }

    pos = sum * 50;

    if (pos > 550)  pos = 550;
    if (pos < -550) pos = -550;

    g_last_position = pos;
    return pos;
}

/*===========================================================================
 * 辅助函数
 *===========================================================================*/
uint8_t sensor_get_black_count(void)
{
    uint8_t i, n = 0;
    for (i = 0; i < 12; i++) if (g_binary[i]) n++;
    return n;
}

uint8_t sensor_get_raw(uint8_t idx)
{
    return (idx < 12) ? g_binary[idx] : 0;
}

/* 消费"新帧"标志：返回自上次调用以来是否收到过完整新帧，并清零。
 * main.c 用它决定这一 tick 要不要更新 D 项微分（只有真有新数据时
 * 差分才有意义），避免重复读同一帧把 D 项算成脉冲噪声。 */
uint8_t sensor_consume_new_frame(void)
{
    if (g_new_frame) {
        g_new_frame = 0;
        return 1;
    }
    return 0;
}

int16_t sensor_get_last_position(void) { return g_last_position; }
bool sensor_is_cross(void) { return false; }
bool sensor_is_lost(void)  { return (sensor_get_black_count() == 0); }