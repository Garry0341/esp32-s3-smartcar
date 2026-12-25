/**
 * @file nvs_config.h
 * @brief 参数持久化：校准数据 + 运行时参数（PID/速度/位移/舵机/补偿脉冲）NVS 存取
 */
#ifndef NVS_CONFIG_H
#define NVS_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* 运行时参数集（Web 可调，保存到 NVS） */
typedef struct {
    /* PID */
    float pid_kp;
    float pid_ki;
    float pid_kd;
    /* 速度 */
    uint32_t cruise_speed;
    uint32_t calib_speed;
    uint32_t park_speed;
    uint32_t accel_rate;
    uint16_t arc_speed_mms;   /* 差动右转快轮速度（mm/s，≈92 对应 1400Hz） */
    uint16_t _pad0;
    /* 动作位移（mm，可正可负） */
    int32_t branch_pickup_mm;  /* 取货区进入距离（进支路直行） */
    int32_t branch_dropoff_mm; /* 入站距离（进支路直行） */
    int32_t pickup_offset_mm;  /* 叉货偏移（掉头后后退叉货，正值） */
    int32_t dropoff_forward_mm;/* 卸货前进 */
    int32_t pickup_return_mm;  /* 叉回后退 */
    int32_t return_goods_mm;   /* 归位前进放回 */
    /* 转向/补偿（脉冲） */
    int32_t turn_90;
    int32_t turn_180;
    int32_t sensor_axle_comp; /* 路口补偿：传感器到后轮轴 */
    /* 舵机 */
    int16_t servo_pickup;     /* 放下角度 */
    int16_t servo_putdown;    /* 抬起角度 */
    /* 时序 */
    uint16_t dropoff_wait_ms;
    uint16_t loop_wait_ms;
} runtime_params_t;

/* 全局运行时参数（main 定义，state_machine/web_server 共享，nvs_config 负责存取） */
extern runtime_params_t g_params;

/**
 * @brief 初始化 NVS
 */
void nvs_config_init(void);

/**
 * @brief 加载运行时参数（无则用 config.h 默认值）
 */
void nvs_config_load(runtime_params_t *out);

/**
 * @brief 保存运行时参数
 */
void nvs_config_save(const runtime_params_t *p);

/**
 * @brief 恢复默认参数（config.h 值）并保存
 */
void nvs_config_reset(runtime_params_t *out);

#endif /* NVS_CONFIG_H */
