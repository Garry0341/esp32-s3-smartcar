/**
 * @file servo.h
 * @brief 舵机控制（50Hz PWM + 角度平滑插值，慢速移动）
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 初始化舵机 PWM（GPIO13，50Hz）
 */
void servo_init(void);

/**
 * @brief 设置目标角度并阻塞等待平滑到位（每 15ms 步进 2°）
 * @param angle_deg 0~180
 */
void servo_set_angle(int16_t angle_deg);

/**
 * @brief 设置目标角度（非阻塞：由内部 esp_timer 每 15ms 自动插值到位）
 */
void servo_set_angle_async(int16_t angle_deg);

/**
 * @brief 保留的空实现：角度插值由内部 esp_timer 驱动，无需外部周期调用
 */
void servo_update(void);

/**
 * @brief 当前实际角度
 */
int16_t servo_get_angle(void);

/**
 * @brief 是否正在移动
 */
bool servo_is_busy(void);

#endif /* SERVO_H */
