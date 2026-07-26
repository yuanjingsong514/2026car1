/**
 * @file    icm45686.c
 * @brief   ICM-45686 陀螺仪 软件 SPI (bit-bang) 驱动 (Z 轴角速度 + Yaw 积分)
 *
 * 引脚分配 (MSPM0G3507, 软件 GPIO 模拟 SPI 模式 3):
 *   PB2 = SCK  (推挽输出)
 *   PB3 = MOSI (推挽输出)
 *   PB4 = CS   (推挽输出, 手动控制)
 *   PB5 = MISO (输入 + 上拉)
 *
 * ★ 软件 SPI 说明:
 *   - 不使用硬件 SPI0, 完全由 GPIO bit-bang 实现
 *   - SPI 模式 3 (CPOL=1, CPHA=1), SCK 空闲高, MSB first
 *   - 适用于任意引脚, 不依赖 SysConfig 的 SPI 硬件外设
 *
 * ICM-45686: 读寄存器 bit7=1, 写寄存器 bit7=0
 */

#include "icm45686.h"
#include "uart_pid.h"

/*=========================================================================
 * 软件 SPI 引脚定义 — PB2=SCK, PB3=MOSI, PB4=CS, PB5=MISO
 *=======================================================================*/

#define ICM_CS_PORT            GPIOB
#define ICM_CS_PIN             DL_GPIO_PIN_4
#define ICM_SCK_PORT           GPIOB
#define ICM_SCK_PIN            DL_GPIO_PIN_2
#define ICM_MOSI_PORT          GPIOB
#define ICM_MOSI_PIN           DL_GPIO_PIN_3
#define ICM_MISO_PORT          GPIOB
#define ICM_MISO_PIN           DL_GPIO_PIN_5

/* SPI 延时: ~0.5us @ 32MHz → 16 cycles, 等效 ~2MHz SPI 时钟 */
static inline void spidelay(void) { delay_cycles(16); }

/*=========================================================================
 * 软件 SPI GPIO 原语
 *=======================================================================*/

static inline void sck_h(void)  { DL_GPIO_setPins(ICM_SCK_PORT, ICM_SCK_PIN); }
static inline void sck_l(void)  { DL_GPIO_clearPins(ICM_SCK_PORT, ICM_SCK_PIN); }
static inline void mosi_h(void) { DL_GPIO_setPins(ICM_MOSI_PORT, ICM_MOSI_PIN); }
static inline void mosi_l(void) { DL_GPIO_clearPins(ICM_MOSI_PORT, ICM_MOSI_PIN); }
static inline void cs_l(void)   { DL_GPIO_clearPins(ICM_CS_PORT, ICM_CS_PIN); }
static inline void cs_h(void)   { DL_GPIO_setPins(ICM_CS_PORT, ICM_CS_PIN); }
static inline uint8_t miso_r(void) { return DL_GPIO_readPins(ICM_MISO_PORT, ICM_MISO_PIN) ? 1 : 0; }

/*=========================================================================
 * 软件 SPI 一字节交换 — 模式 3 (CPOL=1, CPHA=1), MSB first
 *
 * 时序: SCK 空闲高 → 每个 bit: MOSI 就位 → SCK↓(数据变) → SCK↑(采样)
 *       在 SCK↑ 后读取 MISO (从设备在该上升沿驱动数据)
 *=======================================================================*/
static uint8_t spi_xfer(uint8_t tx)
{
    uint8_t rx = 0;
    for (uint8_t i = 0; i < 8; i++) {
        /* 设 MOSI (MSB first) */
        if (tx & 0x80) mosi_h(); else mosi_l();
        tx <<= 1;

        spidelay();
        sck_l();                          /* SCK↓: 数据变 (第一个边沿) */
        spidelay();
        sck_h();                          /* SCK↑: 数据采样 (第二个边沿) */

        /* 在 SCK↑ 后读取 MISO */
        rx = (rx << 1) | miso_r();

        spidelay();
    }
    /* SCK 恢复空闲高 */
    return rx;
}

/*=========================================================================
 * GPIO 初始化 (软件 SPI 引脚)
 *=======================================================================*/
static void icm_gpio_init(void)
{
    /* PB4 = CS, 推挽输出, 初始高 */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM17);   /* PINCM17 = PB4 */
    DL_GPIO_setPins(ICM_CS_PORT, ICM_CS_PIN);
    DL_GPIO_enableOutput(ICM_CS_PORT, ICM_CS_PIN);

    /* PB2 = SCK, 推挽输出, 空闲高 (CPOL=1) */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM15);   /* PINCM15 = PB2 */
    DL_GPIO_setPins(ICM_SCK_PORT, ICM_SCK_PIN);
    DL_GPIO_enableOutput(ICM_SCK_PORT, ICM_SCK_PIN);

    /* PB3 = MOSI, 推挽输出 */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM16);   /* PINCM16 = PB3 */
    DL_GPIO_clearPins(ICM_MOSI_PORT, ICM_MOSI_PIN);
    DL_GPIO_enableOutput(ICM_MOSI_PORT, ICM_MOSI_PIN);

    /* PB5 = MISO, 输入 + 上拉 (防止悬空干扰) */
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM18,   /* PINCM18 = PB5 */
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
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

/* Burst 读: CS 保持低电平, 连续读 len 字节 */
static void icm_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    cs_l();
    spi_xfer(reg | 0x80);        /* 读模式 */
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = spi_xfer(0x00); /* 连续读, 地址自增 */
    }
    cs_h();
}

/* 读单轴 16 位 — ★ ICM45686 默认小端数据 (SREG_CTRL.sreg_data_endian_sel=0)
 *
 * 根因 (2026-07-26 串口实测定位): hi 字节是合理小角速度, lo 恒 00。
 *   串口 16 组数据 hi=0x05~0x2A (静止 ±0.3°/s), lo=00/FF。
 *   ICM45686 默认小端: GYRO_DATA_Z1_UI(0x0A)=低字节, Z0_UI(0x0B)=高字节
 *   (与 ICM-42688 大端相反! 42688 是 1=高 0=低)
 *   小端拼: (lo<<8)|hi → 0x0015=21 → 21/131=0.16°/s ✅ 静止正常
 *
 * 命名误导: 寄存器叫 Z1/Z0 但 1 是低字节 (小端), 别被名字带偏。
 * 温度同理 (TEMP_DATA1=0x0C 低, TEMP_DATA0=0x0D 高)。
 *
 * 用两次单字节读 (非 burst), 因 burst 时序在 ICM45686 上未验证。
 * 待 burst 修好后可改回 icm_read_regs (注意 buf[0] 是低字节)。 */
static int16_t icm_read_axis_raw(uint8_t reg_lo)
{
    uint8_t lo = icm_read_reg(reg_lo);        /* 低字节 (Z1=0x0A) */
    uint8_t hi = icm_read_reg(reg_lo + 1);    /* 高字节 (Z0=0x0B) */
    return (int16_t)(((uint16_t)hi << 8) | lo);   /* 小端拼 */
}

/*=========================================================================
 * 零飘 / 温漂 处理参数 (移植自 MPU6050 进阶版 mpu6050.c)
 *
 *   三招组合治"静止 GZ 乱跳 + Yaw 漂走":
 *     1) 静止判定带 STILL_BAND: |gz| < 此值视为车没在转 → 进动态零偏跟踪
 *     2) 动态零偏跟踪: 静止时 gz 读数即实时零偏, 缓慢吃进 bias
 *        (每帧 1/TRACK_DIV, 约 10s 收敛), 补温漂 + 开机校准残差
 *     3) 积分死区 DEADBAND: |gz| < 此值不积分, 切断静止微积分漂移
 *
 *   调参依据 (看 OLED 1秒统计 n:/x: 去偏极值):
 *     DEADBAND  ≈ max(|n|,|x|) + 余量   (盖住静止噪声)
 *     STILL_BAND ≈ DEADBAND × 2         (跟踪带略宽于死区)
 *     TRACK_DIV 越大收敛越慢越稳 (默认 32 ≈ 10s)
 *
 *   ±250dps 下 131 LSB = 1°/s; 30 LSB ≈ 0.23°/s。
 *=======================================================================*/
#define ICM_DEADZONE_LSB         50      /* 积分死区 (LSB) — 加大覆盖零偏残差 */
#define ICM_STILL_BAND_LSB       100     /* 静止判定带 (LSB), 用于动态零偏跟踪 */
#define ICM_BIAS_TRACK_DIV       16      /* 零偏跟踪速率: bias += gz/16 (≈5s收敛, 加快) */

/*=========================================================================
 * 内部状态
 *=======================================================================*/
static float s_gyro_z_bias = 0;      /* Z 轴零偏 (LSB), 开机校准 + 运行时动态跟踪 */
static int32_t s_yaw_cd = 0;        /* Yaw 积分 (centidegree, 1°=100), int32 不溢出 */
static uint8_t s_last_whoami = 0;   /* 上次读到的 WHO_AM_I */
uint8_t g_spi_err_count = 0;        /* SPI 错误次数 */

/*=========================================================================
 * 公开 API
 *=======================================================================*/

uint8_t icm45686_get_last_whoami(void) { return s_last_whoami; }

int32_t icm45686_diag_get_bias(void) { return (int32_t)s_gyro_z_bias; }

bool icm45686_init(void)
{
    icm_gpio_init();
    delay_cycles(CPUCLK_FREQ / 100);   /* 10ms */

    /* 1. WHO_AM_I 自检 */
    (void)icm_read_reg(ICM_REG_WHO_AM_I);   /* 预热 */
    uint8_t who = icm_read_reg(ICM_REG_WHO_AM_I);
    s_last_whoami = who;
    if (who != ICM_WHO_AM_I_EXPECTED) {
        return false;
    }

    /* 1.5 SPI 噪声测试 */
    g_spi_err_count = icm45686_spi_noise_test(100);

    /* 2. 不软复位, 直接配置 */

    /* 3. GYRO_CONFIG0: ±250dps + 200Hz
     *    寄存器布局: 低4位=ODR, 高4位=FS_SEL (官方 inv_imu_regmap_le.h)
     *    = (ICM_GYRO_FS_250DPS << 4) | ICM_GYRO_ODR_200HZ = (0x04<<4)|0x08 = 0x48 */
    icm_write_reg(ICM_REG_GYRO_CONFIG0,
                  (ICM_GYRO_FS_250DPS << 4) | ICM_GYRO_ODR_200HZ);
    icm_write_reg(ICM_REG_ACCEL_CONFIG0, 0x00);

    /* 4. PWR_MGMT0: 陀螺低噪声模式 */
    icm_write_reg(ICM_REG_PWR_MGMT0,
                  (ICM_GYRO_MODE_LN << 2) | ICM_ACCEL_MODE_OFF);

    delay_cycles(CPUCLK_FREQ / 20);   /* 50ms */

    /* 5. 零偏校准: 丢 50 个预热样本 (陀螺刚开 LN 模式瞬态不稳),
     *    再采 200 次, 去掉最小/最大值后平均 — 抗 SPI 偶发尖刺。
     *    (MPU6050 零飘处理同理: 静止采多帧 + 去极值, 比纯平均更鲁棒) */
    for (uint8_t i = 0; i < 50; i++) {
        (void)icm_read_axis_raw(ICM_REG_GYRO_DATA_Z1_UI);
        delay_cycles(CPUCLK_FREQ / 200);   /* 5ms */
    }
    int32_t sum = 0;
    int16_t bmin = 32767, bmax = -32768;
    for (uint16_t i = 0; i < 200; i++) {
        int16_t v = icm_read_axis_raw(ICM_REG_GYRO_DATA_Z1_UI);
        sum  += v;
        if (v < bmin) bmin = v;
        if (v > bmax) bmax = v;
        delay_cycles(CPUCLK_FREQ / 200);   /* 5ms */
    }
    s_gyro_z_bias = (float)(sum - bmin - bmax) / 198.0f;  /* 去极值平均 */
    s_yaw_cd = 0;
    return true;
}

int16_t icm45686_read_gyro_z(void)
{
    /* 过采样降噪 (针对软件 SPI 偶发位翻转 + 传感器本底噪声, 均为随机噪声):
     *   连续 4 次 burst 读, 去掉最大/最小, 剩 2 个平均。
     *   静止时 Z 轴乱跳的根因是软件 SPI 噪声, 过采样可直接压低 P-P。
     *   4 次 burst 约 40us, 对 5ms 节拍占比 <1%, 无影响。
     *   若仍抖: 把 4 改成 8 (去极值后剩 6 个平均), 降噪再 ×1.7。 */
    int32_t sum = 0;
    int16_t vmin = 32767, vmax = -32768;
    for (uint8_t i = 0; i < 4; i++) {
        int16_t v = icm_read_axis_raw(ICM_REG_GYRO_DATA_Z1_UI);
        sum += v;
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }
    int16_t raw = (int16_t)((sum - vmin - vmax) / 2);   /* 去极值, 2 个平均 */
    return (int16_t)(raw - s_gyro_z_bias);              /* 去偏 */
}

int16_t icm45686_read_gyro_z_raw(void)
{
    return icm_read_axis_raw(ICM_REG_GYRO_DATA_Z1_UI);
}

/*=========================================================================
 * Yaw 积分 (移植自 MPU6050 进阶版, centidegree)
 *
 *   每 5ms 调一次: 读 Z 轴 → 动态零偏跟踪 → 死区 → 积分。
 *   s_yaw_cd 单位 centidegree (1°=100), int32 累加 (±2100万°不溢出)。
 *
 *   ★ 积分系数: 理论 gz/262 (gz LSB × 5ms / 131 LSB/(°/s) × 100)。
 *     实际节拍受主循环体耗时影响, 若实测 yaw 偏差大, 校准此除数
 *     (MPU6050 实测从理论 262 标到 20, ICM 这里先用理论值, 待实测标定)。
 *
 *   返回 int16 截断值 (±327.67°), 超范围用 icm45686_get_yaw_cd 取 int32 原值。
 *=========================================================================*/
/*=========================================================================
 * Yaw 工作模式开关
 *   1 = 纯积分 (无死区/无跟踪) — 用于标定积分系数, 慢转不丢角度
 *   0 = 死区+动态跟踪 — 实用模式, 压静止零飘 (但慢转会丢角度)
 * 标定流程: 先设 1, 转 90° 调系数到显示 90; 再设 0 验证零飘
 *=======================================================================*/
#define ICM_YAW_PURE_INTEGRAL    1

int16_t icm45686_get_yaw(void)
{
    int16_t gz_raw = icm_read_axis_raw(ICM_REG_GYRO_DATA_Z1_UI);  /* 原始 (未减 bias) */
    int16_t gz     = (int16_t)(gz_raw - s_gyro_z_bias);           /* 去偏 */

#if ICM_YAW_PURE_INTEGRAL
    /* 纯积分: 不判静止、不跟踪、不死区。慢转不丢角度, 用于标定系数。
     * 静止会单向漂 (零偏残差), 这是预期的 — 标定完切回 0 即可。
     * ★ 实测标定 (2026-07-26 纯积分模式, 多次手动转 90°):
     *   系数 64→75°, 69→78.7/85.8°, 77→100°。手动散度 ±7° > 系数步长, 标定到极限。
     *   取中值 73 (约 ±8% 精度)。如需更准需用转台/匀速电机标定, 手动已无意义。
     *   理论值参考: ±250dps 灵敏度 131 LSB/(°/s), 节拍 200Hz → 系数理论 50,
     *   实测需 73, 偏大 1.46x, 推测 ICM45686 实际灵敏度约 90 LSB/(°/s)。 */
    s_yaw_cd += (int32_t)gz * 73 / 13100;
#else
    /* 静止时动态跟踪零偏 (温漂补偿) — 移植自 MPU6050 */
    if (gz < ICM_STILL_BAND_LSB && gz > -ICM_STILL_BAND_LSB) {
        s_gyro_z_bias += (float)gz / ICM_BIAS_TRACK_DIV;
        gz = (int16_t)(gz_raw - s_gyro_z_bias);                   /* 跟踪后重算 gz */
    }

    /* 积分死区: 静止不积分, 切断微积分漂移 */
    if (gz > ICM_DEADZONE_LSB || gz < -ICM_DEADZONE_LSB) {
        s_yaw_cd += (int32_t)gz * 73 / 13100;
    }
#endif

    /* int32 → int16 截断返回 (兼容旧 API) */
    int32_t y = s_yaw_cd;
    if (y > 32767)  y = 32767;
    if (y < -32768) y = -32768;
    return (int16_t)y;
}

int32_t icm45686_get_yaw_cd(void) { return s_yaw_cd; }

void icm45686_reset_yaw(void) { s_yaw_cd = 0; }

/*=========================================================================
 * 诊断 API
 *=======================================================================*/

uint8_t icm45686_read_reg(uint8_t reg) { return icm_read_reg(reg); }

void icm45686_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    icm_read_regs(reg, buf, len);
}

void icm45686_read_gyro_xyz(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];
    icm_read_regs(ICM_REG_GYRO_DATA_X1_UI, buf, 6);
    /* ICM45686 小端: buf[0]=X低, buf[1]=X高, ... (与 42688 大端相反) */
    *gx = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    *gy = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    *gz = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
}

float icm45686_read_temp_c(void)
{
    int16_t raw = icm_read_axis_raw(0x0C);
    return 25.0f + (float)raw / 128.0f;
}

int16_t icm45686_get_bias_z(void) { return (int16_t)s_gyro_z_bias; }

uint8_t icm45686_spi_noise_test(uint8_t count)
{
    uint8_t err = 0;
    for (uint8_t i = 0; i < count; i++) {
        if (icm_read_reg(ICM_REG_WHO_AM_I) != ICM_WHO_AM_I_EXPECTED)
            err++;
    }
    return err;
}

uint8_t icm45686_read_reg_pub(uint8_t reg) { return icm_read_reg(reg); }

int16_t icm45686_diag_read_z(uint8_t *hi_byte, uint8_t *lo_byte)
{
    uint8_t hi_single = icm_read_reg(ICM_REG_GYRO_DATA_Z1_UI);
    uint8_t lo_single = icm_read_reg(ICM_REG_GYRO_DATA_Z0_UI);
    *hi_byte = hi_single;
    *lo_byte = lo_single;
    return icm_read_axis_raw(ICM_REG_GYRO_DATA_Z1_UI);
}
