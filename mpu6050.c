/**
 * @file    mpu6050.c
 * @brief   MPU6050 独立软件 I2C (PA8=SDA, PA9=SCL)
 *          不和 OLED 共用，完全独立
 */

#include "mpu6050.h"

/*=================================================================
 * 独立软件 I2C (仅 MPU6050 使用, PA8=SDA, PA9=SCL)
 *=================================================================*/
static inline void sda_l(void) {
    DL_GPIO_enableOutput(MPU_SDA_PORT, MPU_SDA_PIN);
    DL_GPIO_clearPins(MPU_SDA_PORT, MPU_SDA_PIN);
}
static inline void sda_h(void) {
    DL_GPIO_disableOutput(MPU_SDA_PORT, MPU_SDA_PIN);
}
static inline void scl_l(void) {
    DL_GPIO_enableOutput(MPU_SCL_PORT, MPU_SCL_PIN);
    DL_GPIO_clearPins(MPU_SCL_PORT, MPU_SCL_PIN);
}
static inline void scl_h(void) {
    DL_GPIO_disableOutput(MPU_SCL_PORT, MPU_SCL_PIN);
}
static inline uint8_t sda_r(void) {
    return DL_GPIO_readPins(MPU_SDA_PORT, MPU_SDA_PIN) ? 1 : 0;
}
static void dly(void) { delay_cycles(40); }

static void i2c_start(void) {
    sda_h(); scl_h(); dly(); sda_l(); dly(); scl_l();
}
static void i2c_stop(void) {
    sda_l(); scl_h(); dly(); sda_h(); dly();
}
static uint8_t i2c_write(uint8_t data) {
    for (uint8_t i = 0; i < 8; i++) {
        if (data & 0x80) sda_h(); else sda_l();
        dly(); scl_h(); dly(); scl_l(); data <<= 1;
    }
    sda_h(); dly(); scl_h(); dly();
    uint8_t ack = sda_r(); scl_l(); dly();
    return ack;
}
static uint8_t i2c_read(uint8_t ack) {
    uint8_t data = 0;
    sda_h();
    for (uint8_t i = 0; i < 8; i++) {
        dly(); scl_h(); dly();
        data = (data << 1) | sda_r();
        scl_l();
    }
    if (ack) sda_l(); else sda_h();
    dly(); scl_h(); dly(); scl_l();
    sda_h();
    return data;
}

/*=================================================================
 * GPIO 初始化
 *=================================================================*/
static void mpu_gpio_init(void)
{
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM19,   /* PA8 */
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM20,   /* PA9 */
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_disableOutput(MPU_SDA_PORT, MPU_SDA_PIN);
    DL_GPIO_disableOutput(MPU_SCL_PORT, MPU_SCL_PIN);
    DL_GPIO_clearPins(MPU_SDA_PORT, MPU_SDA_PIN);
    DL_GPIO_clearPins(MPU_SCL_PORT, MPU_SCL_PIN);
    delay_cycles(CPUCLK_FREQ / 100);
}

/*=================================================================
 * MPU6050 操作
 *=================================================================*/
static void mpu_write_reg(uint8_t reg, uint8_t val)
{
    i2c_start();
    i2c_write(MPU6050_ADDR << 1);
    i2c_write(reg);
    i2c_write(val);
    i2c_stop();
}

static uint8_t mpu_read_reg(uint8_t reg)
{
    uint8_t val;
    i2c_start();
    i2c_write(MPU6050_ADDR << 1);
    i2c_write(reg);
    i2c_start();
    i2c_write((MPU6050_ADDR << 1) | 1);
    val = i2c_read(0);
    i2c_stop();
    return val;
}

static int16_t mpu_read_16(uint8_t reg_h)
{
    uint8_t h, l;
    i2c_start();
    i2c_write(MPU6050_ADDR << 1);
    i2c_write(reg_h);
    i2c_start();
    i2c_write((MPU6050_ADDR << 1) | 1);
    h = i2c_read(1);
    l = i2c_read(0);
    i2c_stop();
    return (int16_t)(((uint16_t)h << 8) | l);
}

/*=================================================================
 * 公开 API
 *=================================================================*/
static int16_t gyro_z_bias = 0;   /* 校准零偏 (运行时会被动态跟踪修正) */

/* Yaw 积分状态 (mpu6050_init 会清零, yaw_update 每 5ms 累加)
 *   ★ 单位: 度 (float, 1.5°=1.5), 不再放大。原 centidegree/100。 */
static float   s_yaw_deg    = 0.0f;    /* 累积偏航角 (度)                 */
static float   s_yaw_locked = 0.0f;    /* 锁定航向 (lock_yaw 存这里)      */
static int16_t s_last_rate  = 0;       /* 最近一次滤波后角速度 (LSB, 微分项用) */

/* gz 卡尔曼滤波状态 (mpu6050_init 会重置; 定义前置让 init 可见) */
typedef struct {
    float x;        /* 状态估计 (滤波后 gz)            */
    float p;        /* 估计不确定性                    */
} kf1_t;
static kf1_t s_gz_kf = { 0.0f, 1000.0f };   /* 初值: x=0, p 大(初始不确定) */

void mpu6050_init(void)
{
    int32_t sum = 0;
    int i;
    mpu_gpio_init();
    delay_cycles(CPUCLK_FREQ / 10);

    mpu_write_reg(0x6B, 0x00);   /* 唤醒 */
    delay_cycles(CPUCLK_FREQ / 10);
    mpu_write_reg(0x1B, 0x00);   /* 陀螺 ±250°/s */
    mpu_write_reg(0x1C, 0x00);   /* 加速度 ±2g */

    /* 校准: 采样 200 次取平均 (小车必须静止) */
    for (i = 0; i < 200; i++) {
        sum += mpu_read_16(0x47);
        delay_cycles(CPUCLK_FREQ / 200);  /* 5ms */
    }
    gyro_z_bias = (int16_t)(sum / 200);

    /* 校准完清零 yaw 起步 + 重置卡尔曼滤波状态 (上电/复位后从干净状态开始) */
    s_yaw_deg    = 0.0f;
    s_yaw_locked = 0.0f;
    s_last_rate  = 0;
    s_gz_kf.x    = 0.0f;
    s_gz_kf.p    = 1000.0f;           /* p 大: 初始不确定, 快速收敛到真实值 */
}

int16_t mpu6050_read_gyro_z(void)
{
    return mpu_read_16(0x47) - gyro_z_bias;   /* 去零偏 */
}

/* 读校准零偏 (诊断/显示用) */
int16_t mpu6050_get_bias(void)
{
    return gyro_z_bias;
}

/*=================================================================
 * Yaw 积分 (Z 轴偏航角, centidegree)
 *
 *   每 5ms 调一次 mpu6050_yaw_update(): 把当前角速度积分成角度。
 *   s_yaw_cd 单位 centidegree (1° = 100), int32 累加。
 *
 *   推导: ±250°/s 量程, LSB ≈ 131/°/s。
 *         每 5ms 角度增量 = gz × 5ms × (1/131)° = gz/262 centidegree。
 *
 *   ★ 标定修正 (2026-07-19 实测): 芯片灵敏度比标称高, 主循环5ms调用下
 *     实测精确 90° = 9000 对应除数 20 (非理论 262)。
 *
 *   ★ 符号 (标定): 逆时针 (CCW) 为正, 顺时针 (CW) 为负。
 *
 *   ★ 动态零偏跟踪 (治静止漂移/温漂, 2026-07-19):
 *     MPU6050 零偏随温度缓慢漂, 校准值会失效。运行时若 |gz| 小于
 *     YAW_STILL_BAND (车没在转), 此时 gz 读数就是实时零偏, 用它缓慢
 *     修正 gyro_z_bias (每帧吃 1/32, 约10s收敛)。车正常转弯 gz 远大于
 *     STILL_BAND, 不进跟踪分支, 不会吃掉真实转向。
 *=================================================================*/
/* ★ Yaw 标定 (度)
 *   s_yaw_deg += gz_f / YAW_LSB_PER_DEG * YAW_CAL_SCALE
 *
 *   ★★ 2026-07-21 实测校准 (关键):
 *     主循环 delay_cycles 版实际节拍比 5ms 慢约 10 倍 (记忆记录),
 *     理论系数 2000 实测转 90° 显示 952 (偏大 10.5 倍)。
 *     实测反推: YAW_LSB_PER_DEG = 2000 × (952/90) ≈ 21000。
 *     现校准到 21000, 转 90° 应显示约 90.0。
 *
 *   YAW_CAL_SCALE: 微调比例 (默认 1.0), 实测 90° 显示偏差时细调:
 *     显示>90 → 调小 (90/显示值); 显示<90 → 调大 (90/显示值)
 */
#define YAW_LSB_PER_DEG        21000.0f /* 实测标定 (主循环慢周期, 非5ms) */
#define YAW_CAL_SCALE          1.014f   /* 校准比例 (转90°偏小~1°, 在陀螺噪声内可接受) */
#define YAW_GZ_DEADBAND        20      /* 积分死区 (LSB), 防静止微积分 */
#define YAW_STILL_BAND          60      /* 静止判定带 (LSB), |gz|<此值视为静止 */
#define YAW_BIAS_TRACK_DIV      32      /* 零偏跟踪速率: bias += gz/32 (约10s收敛) */

/*=================================================================
 * gz 卡尔曼滤波 (一维浮点, 治陀螺高频噪声 → yaw 平滑不抖)
 *
 *   状态模型: 角速度恒定 (x_k = x_{k-1}), 无控制输入。
 *   每帧:
 *     预测  x_pred = x          p_pred = p + Q
 *     更新  k = p_pred / (p_pred + R)
 *           x = x_pred + k * (gz_meas - x_pred)
 *           p = (1 - k) * p_pred
 *
 *   ★ Q (过程噪声): 越大越信任测量→响应快但滤得少; 越小越平滑但滞后。
 *   ★ R (测量噪声): 越大越不信任测量→更平滑但滞后; 越小越跟测量。
 *   初值 Q=0.5 / R=8.0: 偏重平滑(陀螺噪声大), 略有滞后可接受。
 *
 *   ★ vs IIR 低通: 卡尔曼增益自适应(误差大时多信任测量, 稳定时多平滑),
 *     理论上比固定 α 的 IIR 更优; 实测差异取决于参数调。
 *=================================================================*/
#define KF_Q                0.3f        /* 过程噪声方差 (减小→更平滑, 治行驶跳变) */
#define KF_R                16.0f       /* 测量噪声方差 (8→16, 更平滑滤电机振动) */

/* 单步卡尔曼: 用新测量 gz_meas 更新状态, 返回滤波后 gz */
static int16_t kf1_step(int16_t gz_meas)
{
    /* 预测 */
    float p_pred = s_gz_kf.p + KF_Q;

    /* 更新 */
    float k = p_pred / (p_pred + KF_R);            /* 卡尔曼增益 (自适应) */
    s_gz_kf.x = s_gz_kf.x + k * ((float)gz_meas - s_gz_kf.x);
    s_gz_kf.p = (1.0f - k) * p_pred;

    return (int16_t)(s_gz_kf.x + 0.5f);            /* 四舍五入回 int16 */
}

/* 每 5ms 调用: 把当前 Z 轴角速度积进 yaw (含动态零偏跟踪 + gz 卡尔曼滤波) */
void mpu6050_yaw_update(void)
{
    int16_t gz_raw = mpu_read_16(0x47);                  /* 原始读数 (未减 bias) */
    int16_t gz     = (int16_t)(gz_raw - gyro_z_bias);    /* 去零偏 */

    /* 静止时动态跟踪零偏 (温漂补偿) */
    if (gz < YAW_STILL_BAND && gz > -YAW_STILL_BAND) {
        gyro_z_bias = (int16_t)(gyro_z_bias + gz / YAW_BIAS_TRACK_DIV);
        gz = (int16_t)(gz_raw - gyro_z_bias);            /* 跟踪后重算 gz */
    }

    /* gz 卡尔曼滤波 (平滑高频噪声, 增益自适应) */
    int16_t gz_f = kf1_step(gz);
    s_last_rate = gz_f;                  /* 存最新角速度供微分项用 */

    /* 积分成度 (用滤波后 gz, 仍加死区双保险防静止漂) */
    if (gz_f > YAW_GZ_DEADBAND || gz_f < -YAW_GZ_DEADBAND) {
        s_yaw_deg += (float)gz_f / YAW_LSB_PER_DEG * YAW_CAL_SCALE;
    }
}

/* 读当前偏航角 (度, float) */
float   mpu6050_get_yaw(void)         { return s_yaw_deg; }

/* 读最近一次滤波后角速度 (LSB, 供 PD 微分项用, 替代 derr) */
int16_t mpu6050_get_rate(void)        { return s_last_rate; }

/* 锁定当前航向 (存到 s_yaw_locked, 供 gap 等模块做基准) */
void    mpu6050_lock_yaw(void)        { s_yaw_locked = s_yaw_deg; }

/* 读锁定航向 (度) */
float   mpu6050_get_locked_yaw(void)  { return s_yaw_locked; }

/* 清零偏航角 (调试/重新起步用) */
void    mpu6050_reset_yaw(void)       { s_yaw_deg = 0.0f; s_yaw_locked = 0.0f; }

/* 直接设置偏航角 (动态校准用: 稳定归位后设为 0) */
void    mpu6050_set_yaw(float deg)    { s_yaw_deg = deg; }
