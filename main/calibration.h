/**
 * @file calibration.h
 * @brief 自动校准：慢速巡线一圈，记录十字路口/T 字路口/整圈脉冲，存 NVS
 */
#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdint.h>
#include <stdbool.h>

/* 校准数据（掉电不丢失，NVS 存储） */
typedef struct {
    int32_t lap_pulses;    /* 整圈脉冲数 */
    int32_t cross_pulses;  /* 十字路口位置（距起点） */
    int32_t t_pulses;      /* T 字路口位置（距起点） */
    uint32_t crc;          /* 校验和 */
} calib_data_t;

/* 全局校准数据（路口检测/状态机使用，由 calibration_load 填充） */
extern calib_data_t g_calib;

/**
 * @brief 从 NVS 加载校准数据（无则用默认值）
 */
void calibration_load(calib_data_t *out);

/**
 * @brief 保存校准数据到 NVS
 */
void calibration_save(const calib_data_t *data);

/**
 * @brief 启动校准流程（阻塞执行）：慢速巡线一圈记录关键脉冲
 * @param out 输出校准结果
 * @return true=成功（回到起点并保存）
 */
bool calibration_run(calib_data_t *out);

/**
 * @brief 出停泊区公共动作（校准与正式演示共用）：
 *        全黑判断停车 → 平滑停车 → 圆弧右转汇入环线 → 脉冲归零
 * @param spd 出站速度（校准用校准速度，正式用巡航速度）
 * @return true=成功；false=超时/急停中止
 */
bool calibration_exit_parking(uint32_t spd);

/**
 * @brief 单独差动右转 90°（动作 6）：圆弧差动，快轮速度 = arc_speed_mms（mm/s），
 *        内外轮 7:1，脉冲 4179/597（结构固定写死）
 */
void action_arc_right(void);

#endif /* CALIBRATION_H */
