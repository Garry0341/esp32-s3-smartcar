/**
 * @file sensor.h
 * @brief 5 路光电传感器（数字量，黑线低电平触发，软件滤波）
 */
#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>
#include <stdbool.h>

#define SENSOR_COUNT 5

/**
 * @brief 初始化 5 路光电 GPIO（输入，上拉可选）
 */
void sensor_init(void);

/**
 * @brief 读取单路原始电平（true=检测到黑线）
 */
bool sensor_read_raw(int ch); /* ch: 0~4 对应 CH1~CH5 */

/**
 * @brief 读取滤波后状态（软件防抖：连续 N 次一致才更新）
 */
bool sensor_read(int ch);

/**
 * @brief 读取 5 路滤波结果打包成位图（bit0=CH1 ... bit4=CH5）
 */
uint8_t sensor_read_all(void);

/**
 * @brief 检测是否全白（巡线丢失）
 */
bool sensor_all_white(void);

/**
 * @brief 检测是否全黑（十字路口）
 */
bool sensor_all_black(void);

/**
 * @brief 读取 5 路状态数组（方便 OLED/Web 显示）
 * @param out 输出数组，长度 5
 */
void sensor_get_states(bool out[SENSOR_COUNT]);

#endif /* SENSOR_H */
