/**
 * @file    vm_sense.h
 * @brief   VM 电压采样接口
 */

#ifndef __VM_SENSE_H__
#define __VM_SENSE_H__

#include <stdint.h>

/* ============================================================
 * VM（电机主电源）电压采样模块
 *
 * ADC_VM_SENSE (ADC0 CH2): PA25
 * 分压比 12.0（同款 AT8236 驱动板检测点的实测值，换板需重新标定）
 * ============================================================ */

/* 使能 ADC 中断。必须在 SYSCFG_DL_init() 之后调用一次。 */
void VmSense_init(void);

/* 阻塞式触发一次 ADC 转换并返回原始 12 位读数（0~4095）。 */
uint16_t VmSense_readRaw(void);

/* 触发并读取，换算成真实 VM 电压（毫伏）。 */
uint32_t VmSense_getVoltageMilliVolts(void);

#endif /* __VM_SENSE_H__ */
