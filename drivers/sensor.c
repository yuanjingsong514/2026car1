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
 * 当前屏蔽: 探头 0、1（左最外两路）、10、11（右最外两路）。
 *===========================================================================*/
#define SENSOR_MASKED(idx)  (((1u<<0)|(1u<<1)|(1u<<10)|(1u<<11)) & (1u<<(idx)))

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
        if (g_binary[i] && !SENSOR_MASKED(i)) sum += w[i];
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
