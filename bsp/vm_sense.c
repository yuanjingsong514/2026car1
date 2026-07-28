/**
 * @file    vm_sense.c
 * @brief   VM（电机主电源）电压采样 — ADC 单次转换
 *
 * ADC_VM_SENSE (ADC0 CH2): PA25
 * 分压比已标定：VM 实际 12V 时，检测点 1V → 分压比 12.0
 * （这是 ackermann_car 同款 AT8236 驱动板检测点的实测值）
 */

#include "vm_sense.h"
#include "ti_msp_dl_config.h"

/* 分压比 — 同款驱动板同检测点，沿用 ackermann_car 的实测值 */
#define VM_SENSE_DIVIDER_RATIO 12.0f

#define ADC_VDDA_MILLIVOLTS 3300u
#define ADC_MAX_RAW_VALUE   4095u

/* ISR 只把"转换完成"告诉阻塞等待的 VmSense_readRaw() */
static volatile bool gConversionDone = false;

void ADC_VM_SENSE_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC_VM_SENSE_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED:
            gConversionDone = true;
            break;
        default:
            break;
    }
}

void VmSense_init(void)
{
    NVIC_EnableIRQ(ADC_VM_SENSE_INST_INT_IRQN);
}

uint16_t VmSense_readRaw(void)
{
    gConversionDone = false;
    DL_ADC12_startConversion(ADC_VM_SENSE_INST);

    while (!gConversionDone) {
        __WFE();
    }

    uint16_t raw = DL_ADC12_getMemResult(ADC_VM_SENSE_INST, DL_ADC12_MEM_IDX_0);

    /* 每次转换完都要重新使能（Single 模式下的固定套路） */
    DL_ADC12_enableConversions(ADC_VM_SENSE_INST);

    return raw;
}

uint32_t VmSense_getVoltageMilliVolts(void)
{
    uint16_t raw = VmSense_readRaw();
    float pinMilliVolts = (float)raw * (float)ADC_VDDA_MILLIVOLTS / (float)ADC_MAX_RAW_VALUE;
    return (uint32_t)(pinMilliVolts * VM_SENSE_DIVIDER_RATIO);
}
