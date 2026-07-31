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
static int16_t  g_last_position;        /* 上次位置 */
/* g_rx_count 定义在 main.c */

/*===========================================================================
 * 探头屏蔽掩码 — 被屏蔽的探头不参与位置加权、不计入黑线计数、
 * sensor_get_raw() 对其返回 0（让 main.c 的急弯判断自动失效）。
 * bit=1 表示该探头被屏蔽（已拆除/不使用）。
 * 当前: 全 12 路启用, 不屏蔽任何探头(12路传感器全部参与)。
 *===========================================================================*/
#define SENSOR_MASKED(idx)  (0)   /* 全12路启用, 无屏蔽 */

static uint8_t s_buf[12];
static uint8_t s_idx = 0;
static uint8_t s_rx   = 0;  /* 0=等'#' 1=收数据 */

/* 接收端行缓冲写指针 (RX_DISPLAY_MODE 用) */
static uint8_t s_rxline_idx = 0;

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
 *
 * ★ RX_DISPLAY_MODE=1 时, 走"行缓冲"分支: 把可显字符累积进 g_rx_line,
 *   遇 \n 结束并置 g_rx_line_ready, 供 main 读取后显示到 OLED。
 *   (传感器 '#'..'!' 协议分支保留, 仅循迹模式用, 接收端不会进入)
 *===========================================================================*/
void sensor_feed_byte(uint8_t b)
{
#if RX_DISPLAY_MODE
    /*=== 接收端: 行缓冲 ===*/
    if (b == '\n') {
        g_rx_line[s_rxline_idx] = '\0';     /* 截断成 C 字符串 */
        g_rx_line_ready = 1;
        s_rxline_idx = 0;
        return;
    }
    if (b == '\r') {
        return;                             /* 忽略 CR, 以 \n 为行尾 */
    }
    if (s_rxline_idx < (RX_LINE_MAX - 1)) {
        g_rx_line[s_rxline_idx++] = (char)b;
    } else {
        /* 溢出: 丢弃本行, 重新等下一行 */
        s_rxline_idx = 0;
    }
    return;
#else
    /*=== 循迹模式: 12 路灰度传感器 '#'..'!' 协议 ===*/
    g_rx_byte_total++;
    g_rx_last_byte = b;

    if (!s_rx) {
        if (b == '#') { s_rx = 1; s_idx = 0; }
        return;
    }

    if (b == '!') {
        for (uint8_t i = 0; i < 12; i++)
            g_binary[i] = (s_buf[i] == '1') ? 1 : 0;
        g_ready = 1;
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
#endif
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
 * 计算黑线位置 — 加权平均 (借鉴 ackermann_car, 替代旧 ±6 累加算法)
 *
 * 权重: weight_i = i - 5.5 (i=0..11), 即 S0=-5.5 ... S5=-0.5 | S6=+0.5 ... S11=+5.5
 * positionIndex = Σ(点亮探头的权重) / 点亮探头数   (加权平均, 不是累加)
 *
 * ★ 与旧 ±6 累加算法的区别:
 *   旧(±6累加): 线压多探头时 index 叠加变大(S6+S7=1.5=单S8, 混淆)
 *   新(i-5.5平均): 线压多探头取平均位置, index 连续(单探头0.5/1.5, 相邻1.0/2.0)
 *   消除"相邻叠加=远端单探头"的混淆, 缓弧线推进时 index 平滑过渡。
 *
 * 返回值: positionIndex × 100 (保留 0.01° 单位习惯, 范围 ±550, 与旧接口兼容)
 *         丢线返回 SENSOR_POSITION_LOST
 *===========================================================================*/
int16_t sensor_calc_position(void)
{
    int8_t activeCount = 0;
    float weightedSum = 0.0f;
    uint8_t i;

    if (!g_ready) return sensor_get_last_position();
    g_ready = 0;

    /* 丢线检测: 12 路全白 → 返回 LOST, 交由上层(line_track)决定如何兜底 */
    if (sensor_get_black_count() == 0) {
        g_last_position = SENSOR_POSITION_LOST;
        return SENSOR_POSITION_LOST;
    }

    for (i = 0; i < 12; i++) {
        if (g_binary[i] && !SENSOR_MASKED(i)) {
            weightedSum += (float)i - 5.5f;
            activeCount++;
        }
    }

    /* 加权平均得 positionIndex (范围 ±5.5), ×100 转成 0.01° 单位 position */
    float positionIndex = weightedSum / (float)activeCount;
    int16_t pos = (int16_t)(positionIndex * 100.0f);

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
    for (i = 0; i < 12; i++) if (g_binary[i] && !SENSOR_MASKED(i)) n++;
    return n;
}

uint8_t sensor_get_raw(uint8_t idx)
{
    /* 屏蔽探头一律返回 0（白），让上层急弯判断不再触发它们 */
    if (SENSOR_MASKED(idx)) return 0;
    return (idx < 12) ? g_binary[idx] : 0;
}

int16_t sensor_get_last_position(void) { return g_last_position; }
bool sensor_is_cross(void) { return false; }
bool sensor_is_lost(void)  { return (sensor_get_black_count() == 0); }
