/**
 * @file intersection.h
 * @brief 路口检测（T 字路口/十字路口/左右边界），光电+脉冲双条件确认
 */
#ifndef INTERSECTION_H
#define INTERSECTION_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    INT_NONE = 0,      /* 无路口 */
    INT_CROSS,         /* 十字路口（5路全黑）→ 货物区 */
    INT_T,             /* T字路口（CH4+CH5黑+CH1-3白）→ 停泊区 */
    INT_BOUND_RIGHT,   /* 右边界（CH4+CH5黑）→ 左转修正 */
    INT_BOUND_LEFT     /* 左边界（CH1+CH2黑）→ 右转修正 */
} intersection_type_t;

/**
 * @brief 初始化路口检测
 */
void intersection_init(void);

/**
 * @brief 根据 5 路光电状态判定路口类型（单次判定，未加脉冲确认）
 */
intersection_type_t intersection_judge(const bool sensor_states[5]);

/**
 * @brief 路口双条件确认（光电条件 + 脉冲计数范围）
 * @param states 5 路光电
 * @param pulses_since_start 从路口参考点累计的脉冲数
 * @return 确认的路口类型
 *
 * 说明：十字路口/T 字路口必须同时满足光电组合且在"上一次记录位置±窗口"内，
 * 边界修正属于实时巡线动作，不参与脉冲确认。
 */
intersection_type_t intersection_check(const bool sensor_states[5], int32_t pulses_since_start);

/**
 * @brief 记录一次路口确认（供脉冲窗口参考）
 */
void intersection_note_position(int32_t pulse_pos);

#endif /* INTERSECTION_H */
