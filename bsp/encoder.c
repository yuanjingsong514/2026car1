/**
 * @file    encoder.c
 * @brief   霍尔编码器 — 软件正交解码 (quadrature decode)
 *
 * 引脚（SysConfig GPIO_ENCODERS）：
 *   电机1（右）：E1A=PB12, E1B=PA13
 *   电机2（左）：E2A=PB17, E2B=PB18
 * 全部使能双边沿中断（RISE_FALL）+ 内部上拉。
 *
 * 这颗芯片 (MSPM0G3507) 只有一路硬件 QEI（TIMG8），两个编码器没法都
 * 用硬件，所以两路都用软件实现真正正交解码。
 */

#include "encoder.h"
#include "start_switch.h"
#include "button.h"
#include "ti_msp_dl_config.h"

/* 两个电机各自的累计脉冲计数，只在 GROUP1_IRQHandler（中断上下文）里写 */
static volatile int32_t gMotor1Count = 0;
static volatile int32_t gMotor2Count = 0;

/* 上一次采样到的 (A<<1|B) 两 bit 状态 */
static volatile uint8_t gMotor1PrevState = 0;
static volatile uint8_t gMotor2PrevState = 0;

/* 两个电机各自的方向符号 — 电机1（右）镜像安装，符号与电机2（左）相反 */
#define ENCODER_MOTOR1_DIRECTION_SIGN (-1)
#define ENCODER_MOTOR2_DIRECTION_SIGN (1)

/* 标准正交编码解码表：下标=(旧状态<<2)|新状态，值是方向增量。
 * 0 表示无效跳变（两路同时变化或漏采样），丢弃不计。 */
static const int8_t kQuadratureTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

static uint8_t readMotor1State(void)
{
    uint8_t a = (DL_GPIO_readPins(GPIO_ENCODERS_E1A_PORT, GPIO_ENCODERS_E1A_PIN) != 0) ? 1u : 0u;
    uint8_t b = (DL_GPIO_readPins(GPIO_ENCODERS_E1B_PORT, GPIO_ENCODERS_E1B_PIN) != 0) ? 1u : 0u;
    return (uint8_t)((a << 1) | b);
}

static uint8_t readMotor2State(void)
{
    uint8_t a = (DL_GPIO_readPins(GPIO_ENCODERS_E2A_PORT, GPIO_ENCODERS_E2A_PIN) != 0) ? 1u : 0u;
    uint8_t b = (DL_GPIO_readPins(GPIO_ENCODERS_E2B_PORT, GPIO_ENCODERS_E2B_PIN) != 0) ? 1u : 0u;
    return (uint8_t)((a << 1) | b);
}

static int8_t quadratureStep(volatile uint8_t *prevState, uint8_t newState)
{
    uint8_t index = (uint8_t)((*prevState << 2) | newState);
    *prevState = newState;
    return kQuadratureTable[index];
}

void Encoder_init(void)
{
    /* 使能编码器中断。多个 GPIO 实例在 PORTB 上有中断 → GPIO_MULTIPLE_GPIOB_INT_IRQN。
     * E1B (PA13) 在 PORTA 上，跟 PORTB 共用同一个 GROUP1 中断号。 */
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    NVIC_EnableIRQ(GPIO_ENCODERS_GPIOA_INT_IRQN);

    /* 上电时先采样一次当前电平作为初始状态，避免第一次中断查表算出错的增量 */
    gMotor1PrevState = readMotor1State();
    gMotor2PrevState = readMotor2State();
}

/* GROUP1_IRQHandler — 编码器 + S2 按键共用
 *
 * PORTB 上挂着 E1A(PB12)、E2A(PB17)、E2B(PB18) 和 S2(PB21) 四个中断源，
 * 共用一个 IIDX 寄存器。每次读只返回"当前最高优先级"的一个 pending 事件，
 * 读完后如果还有别的事件在排队，寄存器会更新成下一个。用循环读到
 * DL_GPIO_IIDX_NO_INTR 为止，避免漏事件。
 *
 * PORTA 上只有 E1B(PA13) 一个中断源，理论上没有排队风险，但同样用循环写法防御。 */
void GROUP1_IRQHandler(void)
{
    DL_GPIO_IIDX gpiobIidx;
    while ((gpiobIidx = DL_GPIO_getPendingInterrupt(GPIO_ENCODERS_E1A_PORT)) != DL_GPIO_IIDX_NO_INTR) {
        switch (gpiobIidx) {
            case GPIO_S2_PIN_S2_IIDX:
                StartSwitch_handlePendingEvent();
                break;
            case GPIO_BUTTONS_BTN1_IIDX:
                Button_handlePendingEvent();
                break;
            case GPIO_ENCODERS_E1A_IIDX:
                gMotor1Count += ENCODER_MOTOR1_DIRECTION_SIGN * quadratureStep(&gMotor1PrevState, readMotor1State());
                DL_GPIO_clearInterruptStatus(GPIO_ENCODERS_E1A_PORT, GPIO_ENCODERS_E1A_PIN);
                break;
            case GPIO_ENCODERS_E2A_IIDX:
                gMotor2Count += ENCODER_MOTOR2_DIRECTION_SIGN * quadratureStep(&gMotor2PrevState, readMotor2State());
                DL_GPIO_clearInterruptStatus(GPIO_ENCODERS_E2A_PORT, GPIO_ENCODERS_E2A_PIN);
                break;
            case GPIO_ENCODERS_E2B_IIDX:
                gMotor2Count += ENCODER_MOTOR2_DIRECTION_SIGN * quadratureStep(&gMotor2PrevState, readMotor2State());
                DL_GPIO_clearInterruptStatus(GPIO_ENCODERS_E2B_PORT, GPIO_ENCODERS_E2B_PIN);
                break;
            default:
                break;
        }
    }

    DL_GPIO_IIDX gpioaIidx;
    while ((gpioaIidx = DL_GPIO_getPendingInterrupt(GPIO_ENCODERS_E1B_PORT)) != DL_GPIO_IIDX_NO_INTR) {
        switch (gpioaIidx) {
            case GPIO_ENCODERS_E1B_IIDX:
                gMotor1Count += ENCODER_MOTOR1_DIRECTION_SIGN * quadratureStep(&gMotor1PrevState, readMotor1State());
                DL_GPIO_clearInterruptStatus(GPIO_ENCODERS_E1B_PORT, GPIO_ENCODERS_E1B_PIN);
                break;
            default:
                break;
        }
    }
}

int32_t Encoder_getMotor1DeltaAndClear(void)
{
    NVIC_DisableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    int32_t delta = gMotor1Count;
    gMotor1Count = 0;
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    return delta;
}

int32_t Encoder_getMotor2DeltaAndClear(void)
{
    NVIC_DisableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    int32_t delta = gMotor2Count;
    gMotor2Count = 0;
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    return delta;
}
