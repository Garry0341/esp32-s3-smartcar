/**
 * @file motor.h
 * @brief 双步进电机 RMT 驱动（平滑加减速、脉冲计数、位置控制）
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include <stdbool.h>

/* 电机侧标识 */
typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT,
    MOTOR_MAX
} motor_side_t;

/* 运动方向 */
typedef enum {
    DIR_FORWARD = 1,   /* 前进 */
    DIR_BACKWARD = -1  /* 后退 */
} motor_dir_t;

/**
 * @brief 初始化双电机（GPIO、RMT 通道、EN 使能）
 */
void motor_init(void);

/**
 * @brief 电机使能/失能（EN 低电平使能）
 */
void motor_enable(bool enable);

/**
 * @brief 单轮以指定频率匀速移动指定脉冲数（阻塞）
 * @param side  左/右
 * @param pulses 脉冲数（>0 正向，<0 反向）
 * @param freq_hz 脉冲频率
 */
void motor_move_pulses(motor_side_t side, int32_t pulses, uint32_t freq_hz);

/**
 * @brief 双轮差速移动（阻塞）：左轮/右轮各自脉冲+频率
 */
void motor_move_differential(int32_t left_pulses, int32_t right_pulses,
                             uint32_t left_freq, uint32_t right_freq);

/**
 * @brief 双轮同步移动（直行/后退），带平滑加减速
 * @param pulses  >0 前进，<0 后退（两轮同向）
 * @param cruise_freq_hz 巡航频率
 */
void motor_move_straight(int32_t pulses, uint32_t cruise_freq_hz);

/**
 * @brief 原地转向（带加减速）
 * @param angle_deg 正=顺时针，负=逆时针（仅支持 90/180 等实际用到的角度）
 */
void motor_turn(int16_t angle_deg);

/**
 * @brief 持续差速驱动（巡线用）：左右轮各自恒频转动，直到 motor_stop_drive()
 * @param left_freq  左轮频率（Hz）
 * @param right_freq 右轮频率（Hz）
 */
void motor_start_drive(uint32_t left_freq, uint32_t right_freq);

/**
 * @brief 停止持续驱动（保留位置）
 */
void motor_stop_drive(void);

/**
 * @brief 平滑停止持续驱动（阻塞）：持续模式频率斜坡降到最低后再停，
 *        避免急停冲击（检测到路口/停车前的滑行减速）
 */
void motor_smooth_stop(void);

/**
 * @brief 实时更新持续驱动频率（巡线 PID 用；当前段结束后生效，平滑过渡）
 */
void motor_set_drive_freqs(uint32_t left_freq, uint32_t right_freq);

/**
 * @brief 急停：立即停止两轮脉冲输出（保持位置），并锁存急停标志，
 *        之后所有电机运动（位置/持续）都被拒绝，直到 motor_resume()
 */
void motor_emergency_stop(void);

/**
 * @brief 清除急停锁存，恢复电机运动（由状态机在 STOP→IDLE/START 合法转换时调用）
 */
void motor_resume(void);

/**
 * @brief 查询急停是否锁存（校准循环等阻塞流程可轮询此标志提前退出）
 */
bool motor_is_estop_latched(void);

/**
 * @brief 读取单轮累计脉冲（int32 计数）
 */
int32_t motor_get_position(motor_side_t side);

/**
 * @brief 清零累计脉冲
 */
void motor_reset_position(void);

/**
 * @brief 查询电机是否正在运动
 */
bool motor_is_busy(void);

#endif /* MOTOR_H */
