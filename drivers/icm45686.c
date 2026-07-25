/**
 * @file    icm45686.c
 * @brief   ICM-45686 陀螺仪 软件 SPI 驱动 (Z 轴角速度 + Yaw 积分)
 *
 * 替换原 mpu6050 软件模块。引脚与寄存器定义见 icm45686.h。
 *
 * SPI 协议 (Mode 0, CPOL=0 CPHA=0, MSB first):
 *   读: 首字节 = reg | 0x80,  随后读 N 字节
 *   写: 首字节 = reg & 0x7F,  随后写 N 字节
 *
 * Yaw 积分约定 (单位 0.1°):
 *   gyro_z(LSB) / 131 (LSB/(°/s)) × dt(s) × 10 (→0.1°)
 *   主循环以固定周期调用 icm45686_get_yaw() 时累加, dt 由调用方隐含。
 */

#include "icm45686.h"
#include "uart_pid.h"

/*=========================================================================
 * 软件 SPI 底层 (Mode 0, MSB first)
 *
 *   CS/SCK/MOSI 为推挽输出; MISO 为输入。
 *   模仿工程现有 bit-bang 风格 (见 oled.c / mpu6050.c), 用 delay_cycles 控速。
 *=======================================================================*/

static inline void cs_l(void) { DL_GPIO_clearPins(ICM_CS_PORT, ICM_CS_PIN); }
static inline void cs_h(void) { DL_GPIO_setPins(ICM_CS_PORT, ICM_CS_PIN); }
static inline void sck_l(void) { DL_GPIO_clearPins(ICM_SCK_PORT, ICM_SCK_PIN); }
static inline void sck_h(void) { DL_GPIO_setPins(ICM_SCK_PORT, ICM_SCK_PIN); }
static inline void mosi_l(void) { DL_GPIO_clearPins(ICM_MOSI_PORT, ICM_MOSI_PIN); }
static inline void mosi_h(void) { DL_GPIO_setPins(ICM_MOSI_PORT, ICM_MOSI_PIN); }
static inline uint8_t miso_r(void) {
    return DL_GPIO_readPins(ICM_MISO_PORT, ICM_MISO_PIN) ? 1 : 0;
}

/* SPI 半周期延时。32MHz 下 delay_cycles(N) ≈ N*31ns。
 * 早期取 2 (62ns) 太紧, 软件 GPIO 翻转 + ICM MISO 输出建立时间不足,
 * 导致连续读 gyro 数据时偶发位错误 → 数值乱跳。
 * 改取 8 (~250ns), 给 SCK 高电平和 MISO 建立充足裕量, 整字节 ~4us, 远够用。 */
static void spi_dly(void) { delay_cycles(8); }

/* 交换一字节 (写 MOSI 同时读 MISO, 全双工) */
static uint8_t spi_xfer(uint8_t tx)
{
    uint8_t rx = 0;
    for (uint8_t i = 0; i < 8; i++) {
        /* Mode 0: SCK 空闲低, 数据在上升沿被从机采样, 故先摆数据再拉高 */
        if (tx & 0x80) mosi_h(); else mosi_l();
        tx <<= 1;
        spi_dly();                 /* MOSI 建立时间 */
        sck_h();
        spi_dly();                 /* SCK 高电平: 等 ICM 在 MISO 上输出数据 */
        rx = (rx << 1) | miso_r(); /* 上升沿后采样 MISO (此时数据已稳定) */
        sck_l();
        spi_dly();                 /* SCK 低电平: 保证最小周期, 防边沿过快 */
    }
    return rx;
}

/*=========================================================================
 * 寄存器读写
 *=======================================================================*/

static void icm_write_reg(uint8_t reg, uint8_t val)
{
    cs_l();
    spi_xfer(reg & 0x7F);   /* 写: bit7=0 */
    spi_xfer(val);
    cs_h();
}

static uint8_t icm_read_reg(uint8_t reg)
{
    uint8_t val;
    cs_l();
    spi_xfer(reg | 0x80);   /* 读: bit7=1 */
    val = spi_xfer(0x00);
    cs_h();
    return val;
}

/* 读 Z 轴角速度 (两次单字节读, 避免 burst 读的地址自增/字节序问题) */
static int16_t icm_read_gyro_z_raw(void)
{
    uint8_t hi = icm_read_reg(ICM_REG_GYRO_DATA_Z1_UI);   /* Z 轴高字节 0x0A */
    uint8_t lo = icm_read_reg(ICM_REG_GYRO_DATA_Z0_UI);   /* Z 轴低字节 0x0B */
    return (int16_t)(((uint16_t)hi << 8) | lo);
}

/*=========================================================================
 * GPIO 初始化
 *
 *   引脚的 PINCM/方向/上下拉已由 SysConfig (SYSCFG_DL_init) 配置完毕,
 *   这里只设置初始输出电平 (CS=高空闲, SCK/MOSI=低)。
 *=======================================================================*/
static void icm_gpio_init(void)
{
    DL_GPIO_enableOutput(ICM_CS_PORT, ICM_CS_PIN);
    DL_GPIO_enableOutput(ICM_SCK_PORT, ICM_SCK_PIN);
    DL_GPIO_enableOutput(ICM_MOSI_PORT, ICM_MOSI_PIN);

    cs_h();            /* 空闲 CS=高 */
    sck_l();           /* Mode 0: SCK 空闲低 */
    mosi_l();
}

/*=========================================================================
 * 内部状态
 *=======================================================================*/
static float s_gyro_z_bias = 0;      /* Z 轴零偏 (LSB), 静止校准 + 运行时自动追踪 */
static int32_t s_yaw_x10 = 0;       /* Yaw 积分 (单位 0.1°) */
static uint8_t s_last_whoami = 0;   /* 上次读到的 WHO_AM_I (供诊断显示) */
uint8_t g_spi_err_count = 0;        /* 诊断: 连续100次读 WHO_AM_I 的错误次数 (0=通信完美) */

/*=========================================================================
 * 公开 API
 *=======================================================================*/

uint8_t icm45686_get_last_whoami(void)
{
    return s_last_whoami;
}

bool icm45686_init(void)
{
    icm_gpio_init();
    delay_cycles(CPUCLK_FREQ / 100);   /* 10ms: 等电源稳定 */

    /* 1. WHO_AM_I 自检: 预热读一次丢弃, 再读判断 */
    (void)icm_read_reg(ICM_REG_WHO_AM_I);   /* 首次读预热 SPI, 丢弃 */
    uint8_t who = icm_read_reg(ICM_REG_WHO_AM_I);
    s_last_whoami = who;    /* 记录, 供 OLED 诊断显示 */
    if (who != ICM_WHO_AM_I_EXPECTED) {
        /* 自检失败: 打印实际读到的值, 跳过后续配置 (器件未响应, 配了也白配) */
        char msg[16];
        uint8_t n = 0;
        msg[n++] = 'I'; msg[n++] = 'C'; msg[n++] = 'M';
        msg[n++] = ' '; msg[n++] = 'E'; msg[n++] = 'R'; msg[n++] = 'R';
        msg[n++] = ':';
        msg[n++] = "0123456789ABCDEF"[(who >> 4) & 0x0F];
        msg[n++] = "0123456789ABCDEF"[who & 0x0F];
        msg[n++] = '\r'; msg[n++] = '\n';
        uart_puts(msg, n);
        return false;
    }

    /* 1.5 诊断: 连续读 WHO_AM_I 100 次, 统计错误数, 判断 SPI 通信稳定性
     *    err=0  → 通信完美, gyro 乱跳是数据寄存器/逻辑问题
     *    err>0  → SPI 通信不稳 (硬件/时序/信号完整性), 延时再改也没用 */
    g_spi_err_count = 0;
    for (uint8_t i = 0; i < 100; i++) {
        if (icm_read_reg(ICM_REG_WHO_AM_I) != ICM_WHO_AM_I_EXPECTED)
            g_spi_err_count++;
        delay_cycles(CPUCLK_FREQ / 1000);   /* 1ms 间隔 */
    }

    /* 2. 配置量程与 ODR (写时设备需 STANDBY/OFF, 默认即如此) */
    /* GYRO_CONFIG0: 高4位=FS_SEL(±250dps=0x4), 低4位=ODR(200Hz=0x8) — 核对自官方 regmap
     *   ★ 早期版本把 FS/ODR 位置写反 (FS放低4位、ODR放高4位), 导致 FS=8(无效量程),
     *     陀螺输出未定义垃圾 → 数值乱跳。现已纠正。 */
    icm_write_reg(ICM_REG_GYRO_CONFIG0,
                  (ICM_GYRO_FS_250DPS << 4) | ICM_GYRO_ODR_200HZ);
    /* ACCEL 关闭 (本工程仅用陀螺 Z 轴), ACCEL_CONFIG0 默认 OFF */
    icm_write_reg(ICM_REG_ACCEL_CONFIG0, 0x00);

    /* 3. 进入低噪声模式: GYRO=LN(0x03), ACCEL=OFF(0x00) */
    icm_write_reg(ICM_REG_PWR_MGMT0,
                  (ICM_GYRO_MODE_LN << 2) | ICM_ACCEL_MODE_OFF);

    delay_cycles(CPUCLK_FREQ / 20);   /* 50ms: 等陀螺稳定 (GYR_STARTUP~70ms 量级) */

    /* 4. 静止零偏校准: 采样 200 次取平均 (小车必须静止) */
    int32_t sum = 0;
    for (uint16_t i = 0; i < 200; i++) {
        sum += icm_read_gyro_z_raw();
        delay_cycles(CPUCLK_FREQ / 200);   /* 5ms → 共 ~1s */
    }
    s_gyro_z_bias = (float)sum / 200.0f;   /* float 存储, 供运行时自动追踪 */
    s_yaw_x10 = 0;
    return true;
}

int16_t icm45686_read_gyro_z(void)
{
    return icm_read_gyro_z_raw() - s_gyro_z_bias;
}

int16_t icm45686_read_gyro_z_raw(void)
{
    /* 原始 LSB (未去零偏), 供 OLED 观察原始读数/零偏大小 */
    return icm_read_gyro_z_raw();
}

int16_t icm45686_get_yaw(void)
{
    /* 主循环节拍 = 5ms (200Hz, 与控制定时器一致)。
     * Δyaw(0.1°) = gyro(LSB) / 131(LSB/(°/s)) × 0.005(s) × 10
     *            = gyro × 50 / 13100  ≈ gyro × 1 / 262
     * 用 32 位累加避免溢出, 返回时饱和到 int16_t。 */
    int16_t raw = icm_read_gyro_z_raw();
    int16_t gz = raw - s_gyro_z_bias;

    /* ★ 静止自动归零 (治零偏漂移):
     *   陀螺零偏会随温度/时间漂移, 开机一次校准不够。
     *   当连续多拍 |gz| 小于阈值 (判为静止) 时, 把 bias 追向当前 raw,
     *   使静止时 gyro 输出趋零, YAW 不再单向漂移。
     *   真正的转动 |gz| 远大于阈值, 不会误触发。
     *   阈值 ~150 LSB (1.1°/s), 连续 40 拍 (200ms) 确认静止, 追踪步长 /32 (快收敛~160ms)。 */
    static uint8_t still_cnt = 0;
    if (gz > -150 && gz < 150) {
        if (still_cnt < 255) still_cnt++;
        if (still_cnt >= 40) {
            /* 指数移动平均, 每 5ms 调 bias, /32 步长约 32×5ms=160ms 收敛 */
            s_gyro_z_bias += (raw - s_gyro_z_bias) / 32.0f;
        }
    } else {
        still_cnt = 0;   /* 检测到转动, 立即退出静止状态 */
    }

    /* 用更新后的 bias 重算 gz (静止时 gz 趋近 0, 漂移被抑制) */
    gz = raw - s_gyro_z_bias;

    s_yaw_x10 += (int32_t)gz * 50 / 13100;

    if (s_yaw_x10 > 32767)  s_yaw_x10 = 32767;
    if (s_yaw_x10 < -32768) s_yaw_x10 = -32768;
    return (int16_t)s_yaw_x10;
}

void icm45686_reset_yaw(void)
{
    s_yaw_x10 = 0;
}
