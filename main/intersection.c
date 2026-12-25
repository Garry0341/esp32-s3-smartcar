/**
 * @file intersection.c
 * @brief 路口检测：T 字路口/十字路口/左右边界
 *
 * 判定表（文档字面实现，实机校准调整）：
 *   十字路口：5 路全黑
 *   T 字路口：CH4+CH5 黑 且 CH1~CH3 全白
 *   右边界：CH4+CH5 黑（实时修正）
 *   左边界：CH1+CH2 黑（实时修正）
 * 十字/T 路口采用"连续帧光电确认 + 脉冲计数窗口"双条件确认（防误判）：
 *   连续 INTERSECT_CONFIRM_FRAMES 帧光电条件一致才算有效（滤抖），
 *   脉冲窗口做二次确认（较宽，容忍校准漂移；无校准数据时退化为纯光电）。
 */
#include "intersection.h"
#include "sensor.h"
#include "calibration.h"
#include "config.h"

/* 路口脉冲确认窗口（±脉冲，围绕校准位置；较宽以容忍打滑/校准漂移） */
#define INTERSECT_WINDOW_PULSES 4000
/* 连续帧确认（每 10ms 一帧） */
#define INTERSECT_CONFIRM_FRAMES 2

static int32_t s_last_note = 0;
static intersection_type_t s_frame_type = INT_NONE;
static uint8_t s_frame_cnt = 0;

void intersection_init(void)
{
    s_last_note = 0;
    s_frame_type = INT_NONE;
    s_frame_cnt = 0;
}

intersection_type_t intersection_judge(const bool states[SENSOR_COUNT])
{
    bool all_black = states[0] && states[1] && states[2] && states[3] && states[4];
    if (all_black) {
        return INT_CROSS;
    }
    /* T 字路口（实机形态多变，日志实测 S[00110]/S[00111]/S[01111]）：
       特征 = CH4 黑 且 CH1 白（右侧连续黑、左侧最外白）。
       弯道形态 S[00101]（CH3+5 黑，CH4 白）/S[01100]（CH1-3 黑，CH4 白）
       不满足 CH4 黑，不会误判。旧判定要求 CH4+CH5 都黑且 CH2 白，
       实机 S[00110]（CH5 白）永远达不到 → 丁字漏检。 */
    if (states[3] && !states[0]) {
        return INT_T;
    }
    if (states[3] && states[4]) {
        return INT_BOUND_RIGHT;
    }
    if (states[0] && states[1]) {
        return INT_BOUND_LEFT;
    }
    return INT_NONE;
}

intersection_type_t intersection_check(const bool states[SENSOR_COUNT], int32_t pulses_since_start)
{
    intersection_type_t t = intersection_judge(states);

    if (t == INT_CROSS || t == INT_T) {
        /* 帧确认：连续 N 帧光电条件一致，滤除抖动/毛刺 */
        if (t == s_frame_type) {
            if (s_frame_cnt < 255) s_frame_cnt++;
        } else {
            s_frame_type = t;
            s_frame_cnt = 1;
        }
        if (s_frame_cnt < INTERSECT_CONFIRM_FRAMES) {
            return INT_NONE;
        }
        /* 脉冲窗口二次确认（防误判）；无校准数据时退化为纯光电采信 */
        int32_t expected = (t == INT_CROSS) ? g_calib.cross_pulses : g_calib.t_pulses;
        if (expected > 0) {
            int32_t diff = pulses_since_start - expected;
            if (diff < -INTERSECT_WINDOW_PULSES || diff > INTERSECT_WINDOW_PULSES) {
                return INT_NONE;   /* 脉冲偏离校准位置过远，忽略（防误判） */
            }
        }
        return t;
    }

    /* 非路口帧：重置帧确认状态（边界/无路口直接返回，不参与帧确认） */
    s_frame_type = INT_NONE;
    s_frame_cnt = 0;
    return t;
}

void intersection_note_position(int32_t pulse_pos)
{
    s_last_note = pulse_pos;
}
