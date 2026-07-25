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
static int16_t gyro_z_bias = 0;   /* 校准零偏 */

void mpu6050_init(void)
{
    int32_t sum = 0;
    mpu_gpio_init();
    delay_cycles(CPUCLK_FREQ / 10);

    mpu_write_reg(0x6B, 0x00);   /* 唤醒 */
    delay_cycles(CPUCLK_FREQ / 10);
    mpu_write_reg(0x1B, 0x00);   /* 陀螺 ±250°/s */
    mpu_write_reg(0x1C, 0x00);   /* 加速度 ±2g */

    /* 校准: 采样 200 次取平均 (小车必须静止) */
    for (int i = 0; i < 200; i++) {
        sum += mpu_read_16(0x47);
        delay_cycles(CPUCLK_FREQ / 200);  /* 5ms */
    }
    gyro_z_bias = (int16_t)(sum / 200);
}

int16_t mpu6050_read_gyro_z(void)
{
    return mpu_read_16(0x47) - gyro_z_bias;   /* 去零偏 */
}
