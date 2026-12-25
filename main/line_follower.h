/**
 * @file line_follower.h
 * @brief 巡线：5 路光电加权重心偏差 + PID 控制（自研，默认 PID 模式）
 */
#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include <stdint.h>
#include <stdbool.h>

/* PID 参数（运行时可调，保存到 NVS） */
typedef struct {
    float kp;
    float ki;
    float kd;
} pid_params_t;

/**
 * @brief 初始化巡线控制器（加载默认 PID 参数）
 */
void line_follower_init(void);

/**
 * @brief 设置 PID 参数（Web 调参入口）
 */
void line_follower_set_pid(float kp, float ki, float kd);

/**
 * @brief 获取当前 PID 参数
 */
pid_params_t line_follower_get_pid(void);

/**
 * @brief 加权重心法计算偏差（-100~+100，>0 偏右，<0 偏左）
 * @param sensor_states 5 路检测结果（true=黑线）
 */
int16_t line_follower_calc_error(const bool sensor_states[5]);

/**
 * @brief PID 运算，输出轮速修正量（Hz）
 * @param error 偏差（-100~+100）
 * @param dt_ms 上次调用以来的毫秒数
 */
int16_t line_follower_pid(int16_t error, uint32_t dt_ms);

/**
 * @brief 巡线控制周期调用：读取传感器→偏差→PID→输出左右轮速差
 * @param base_freq_hz 基础巡航频率
 * @param out_left_freq 输出：左轮频率
 * @param out_right_freq 输出：右轮频率
 */
void line_follower_run(uint32_t base_freq_hz, uint32_t *out_left_freq, uint32_t *out_right_freq);

#endif /* LINE_FOLLOWER_H */
