/**
 * @file config.h
 * @brief SmartCarcode 全部预定义参数（2026-08-20 与用户逐项确认）
 *
 * 所有"动作类"参数均可通过 Web UI 修改并保存到 NVS（用户实机自校准）。
 */
#ifndef CONFIG_H
#define CONFIG_H

#include "driver/gpio.h"

/* ==================== 测试模式开关 ==================== */
/* 0 = 正常演示固件
   1 = 轮子 90° 角度核对（左/右轮各转 800 脉冲循环；90°=16细分正确）
   2 = 巡线测试（上电低速巡线跟随，OLED 实时显示 5 路传感器/偏差/轮速）
   测完务必改回 0 再编译正式版。 */
#define TEST_MODE 0

/* 电机方向补偿：以"圆弧转向版(0,1)"为基准，两轮实测都反 → 左右都取反。
   若某轮仍反，单独对调该轮 1/0。 */
#define MOTOR_LEFT_DIR_REVERSE  1
#define MOTOR_RIGHT_DIR_REVERSE 0

/* 出停泊区圆弧右转汇入（结构固定，算一次写死，90° 圆弧切入，避免万向轮直冲出边）：
   右转圆心在右轮内侧 → 左轮为外轮(半径175mm)、右轮为内轮(半径25mm)，差=轮距150mm。
   90° 弧长：左 = π×175/2 = 274.9mm → 4179 脉冲；右 = π×25/2 = 39.3mm → 597 脉冲。
   频率 左:右 = 7:1 → 1400Hz : 200Hz；临时用 ARC_ACCEL 提速（≈4s 完成）。
   实测验证：车应右转 90° 切进线；若左转则说明左右轮接线/定义反了。 */
#define ARC_LEFT_PULSES   4179
#define ARC_RIGHT_PULSES  597
#define ARC_LEFT_SPEED    1400
#define ARC_RIGHT_SPEED   200
#define ARC_ACCEL         1500

/* 差动右转快轮速度（mm/s，Web 可调；1400Hz ÷ 15.2脉冲/mm ≈ 92mm/s） */
#define ARC_SPEED_MMS_DEFAULT 92
/* 圆弧差速比（外轮:内轮 = 7:1，用户几何计算：半径 175:25） */
#define ARC_RATIO 7

/* 动作位移默认值（mm，Web 可调，用户实机校准） */
#define BRANCH_PICKUP_MM_DEFAULT 200   /* 取货区进入距离（进支路直行） */
#define BRANCH_DROPOFF_MM_DEFAULT 200  /* 入站距离（进支路直行） */
#define PICKUP_OFFSET_MM_DEFAULT 66    /* 叉货偏移（1000脉冲÷15.2≈66mm） */
#define DROPOFF_FORWARD_MM_DEFAULT 66  /* 卸货前进 */
#define PICKUP_RETURN_MM_DEFAULT 66    /* 叉回后退 */
#define RETURN_GOODS_MM_DEFAULT 66     /* 归位前进放回 */

/* ==================== 硬件引脚（N16R8 安全版，已确认） ==================== */
/* 步进电机 */
#define PIN_STEP_LEFT GPIO_NUM_1
#define PIN_DIR_LEFT GPIO_NUM_2
#define PIN_EN_MOTORS GPIO_NUM_3 /* 两电机 EN 并联共用（用户确认手动并联） */
#define PIN_STEP_RIGHT GPIO_NUM_4
#define PIN_DIR_RIGHT GPIO_NUM_5

/* 光电传感器（黑线低电平触发） */
#define PIN_SENSOR_CH1 GPIO_NUM_8 /* 最左侧 */
#define PIN_SENSOR_CH2 GPIO_NUM_9
#define PIN_SENSOR_CH3 GPIO_NUM_10 /* 中间（偏内侧（右侧）巡线） */
#define PIN_SENSOR_CH4 GPIO_NUM_11
#define PIN_SENSOR_CH5 GPIO_NUM_12 /* 最右侧 */

/* 舵机 */
#define PIN_SERVO GPIO_NUM_15

/* OLED I2C */
#define PIN_OLED_SDA GPIO_NUM_14
#define PIN_OLED_SCL GPIO_NUM_13

/* 按键（高电平触发） */
#define PIN_KEY1 GPIO_NUM_16 /* 启动/暂停 */
#define PIN_KEY2 GPIO_NUM_17 /* 停止/复位 */
#define PIN_KEY3 GPIO_NUM_18 /* 校准模式 */
#define PIN_KEY4 GPIO_NUM_21 /* 紧急停止 */

/* 串口调试 */
#define PIN_UART_TX GPIO_NUM_43
#define PIN_UART_RX GPIO_NUM_44

/* 电压检测 ADC1_CH5 */
#define PIN_ADC_VOLTAGE 6

/* ==================== 电机/机械参数 ==================== */
#define MOTOR_STEP_ANGLE 1.8f                                        /* 步进角（度） */
#define MOTOR_MICROSTEP 16                                           /* 细分倍数 */
#define MOTOR_STEPS_PER_REV 3200                                     /* 16细分：每圈3200脉冲 */
#define WHEEL_DIAMETER_MM 67.0f                                      /* 轮径（实测，商家65弃用） */
#define WHEEL_CIRCUMFERENCE_MM (WHEEL_DIAMETER_MM * 3.1415926f)      /* ≈210.5 */
#define WHEEL_BASE_MM 150.0f                                         /* 左右轮中心间距（实测） */
#define SENSOR_TO_AXLE_MM 100.0f                                     /* 光电传感器到后轮轴距离（实测；后轮=差动主动轮，前轮=万向轮） */
#define PULSES_PER_MM (MOTOR_STEPS_PER_REV / WHEEL_CIRCUMFERENCE_MM) /* ≈15.2 脉冲/mm */

/* 速度（Hz = 脉冲/秒） */
#define MOTOR_CRUISE_SPEED 3200
#define MOTOR_ACCEL_RATE 400
#define MOTOR_CALIB_SPEED 500   /* 校准慢速，弯道稳跟线 */
#define MOTOR_PARK_SPEED 300
#define MOTOR_MIN_SPEED 100
#define MOTOR_MAX_SPEED 4000 /* 频率上限（防高速丢步/堵转，巡线 PID 与持续驱动均钳制） */

/* ==================== 环线默认脉冲（校准后自动覆盖，首次烧录默认值） ==================== */
#define LAP_PULSES_DEFAULT 30000
#define CROSS_PULSES_DEFAULT 15000
#define T_PULSES_DEFAULT 30000

/* 路口补偿：传感器检测到路口后，再走"传感器到后轮轴距离"轮子才压路口（用户确认） */
#define SENSOR_TO_AXLE_PULSES ((int32_t)(SENSOR_TO_AXLE_MM * PULSES_PER_MM)) /* ≈1520 */

/* 原地转向脉冲（理论值，实机打滑需校准，Web 可调） */
/* 原地转角度：两轮反向，每轮走 (π×轮距×角度/360) 弧长 */
#define TURN_90_PULSES ((int32_t)(3.1415926f * WHEEL_BASE_MM * 90.0f / 360.0f * PULSES_PER_MM))   /* ≈1790 */
#define TURN_180_PULSES ((int32_t)(3.1415926f * WHEEL_BASE_MM * 180.0f / 360.0f * PULSES_PER_MM)) /* ≈3581 */

/* 取/放货动作位移（预定义初值，Web 可调，用户实机校准） */
#define PICKUP_BACKUP_PULSES 1000   /* 取货：叉臂放下后后退插入货物 */
#define DROPOFF_FORWARD_PULSES 1000 /* 放货：叉臂放下后前进抽出 */
#define PICKUP_RETURN_PULSES 1000   /* 叉回：后退把货叉回 */

/* ==================== 舵机（用户确认 0°=放下，180°=抬起） ==================== */
#define SERVO_PWM_FREQ 50       /* Hz */
#define SERVO_PWM_MIN_MS 0.5f   /* 0° 对应高电平 ms（标准9G舵机） */
#define SERVO_PWM_MAX_MS 2.5f   /* 180° 对应高电平 ms */
#define SERVO_PICKUP_ANGLE 90   /* 放下（取/放货） */
#define SERVO_PUTDOWN_ANGLE 180 /* 抬起（运货） */
#define SERVO_MOVE_STEP_MS 15   /* 角度插值步进周期（平滑慢速） */
#define SERVO_MOVE_STEP_ANGLE 2 /* 每步角度增量 */

/* ==================== 巡线 PID（默认 PID 模式，用户确认） ==================== */
#define CONTROL_MODE_PID 1
#define CONTROL_MODE CONTROL_MODE_PID
/* 2026-08-23 实机调参：巡线 dt≈10ms，kd 禁用（微分爆炸）；kd=0。
   kp 演进：7.8 单独巡线甜点 → 叠加弯道前馈后过冲（误记录），降至 7.4。
   Web 页可实时微调。 */
#define PID_KP_DEFAULT 7.4f
#define PID_KI_DEFAULT 0.0f
#define PID_KD_DEFAULT 0.0f

/* ==================== 电压（仅显示电量，不做保护——用户确认） ==================== */
#define ADC_VOLTAGE_DIVIDER 5.0f   /* 分压比 */
#define BATTERY_FULL_VOLTAGE 12.6f /* 满电电压 */
#define BATTERY_ZERO_VOLTAGE 7.4f  /* 零电电压 */
#define BATTERY_LEVELS 5           /* 电量格数 */

/* ==================== 按键 ==================== */
#define KEY_DEBOUNCE_MS 50
#define KEY_LONG_PRESS_MS 2000

/* ==================== OLED ==================== */
#define OLED_I2C_ADDR 0x3C
#define OLED_WIDTH 128
#define OLED_HEIGHT 64

/* ==================== WiFi ==================== */
#define WIFI_SSID "smartcar"
#define WIFI_PASS "12345678"  /* 默认占位 AP 密码，实机烧录前请自行修改 */

/* ==================== 动作时序 ==================== */
#define HOME_EXIT_PULSES 500     /* 出停泊区直行距离（预定义初值，实机校准） */
#define DROPOFF_WAIT_MS 2000     /* 卸货后等待时长（可调） */
#define LOOP_WAIT_MS 2000        /* 圈间等待（可调） */
#define LINE_LOST_TIMEOUT_MS 500 /* 巡线丢失判定（全白超时→异常） */

#endif /* CONFIG_H */
