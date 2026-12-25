/**
 * @file adc.h
 * @brief 电池电压检测（ADC1_CH5，5 倍分压；仅显示电量，不保护）
 */
#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/**
 * @brief 初始化 ADC（GPIO6，衰减 11dB）
 */
void adc_init(void);

/**
 * @brief 读取电池电压（V，已除分压比）
 */
float adc_read_battery_voltage(void);

/**
 * @brief 读取电量格（0~5，12.6V 满 5 格，7.4V 0 格，线性映射）
 */
uint8_t adc_battery_level(void);

#endif /* ADC_H */
