/**
 * @file sensor.c
 * @brief 5 路光电传感器（数字量，黑线低电平触发，软件滤波）
 *
 * 极性翻转：GPIO 低电平 = 检测到黑线 = 逻辑 true。
 * 软件防抖：同一逻辑电平连续 3 次采样一致才更新滤波状态。
 */
#include <stdint.h>
#include <stdbool.h>

#include "esp_log.h"
#include "driver/gpio.h"

#include "config.h"
#include "sensor.h"

static const char *TAG = "sensor";

#define DEBOUNCE_SAMPLES 3   /* 连续一致采样次数 */

static const gpio_num_t s_pins[SENSOR_COUNT] = {
    PIN_SENSOR_CH1,  /* 最左侧 */
    PIN_SENSOR_CH2,
    PIN_SENSOR_CH3,  /* 中间 */
    PIN_SENSOR_CH4,
    PIN_SENSOR_CH5,  /* 最右侧 */
};

/* 滤波状态机：candidate=候选电平，count=候选已连续出现的次数，stable=滤波输出 */
static bool     s_stable[SENSOR_COUNT];
static bool     s_candidate[SENSOR_COUNT];
static uint8_t  s_count[SENSOR_COUNT];

/**
 * @brief 读取单路原始电平并做极性翻转（true=检测到黑线）
 */
static bool read_raw_level(int ch)
{
    /* 低电平=黑线=逻辑 true */
    return (gpio_get_level(s_pins[ch]) == 0);
}

/**
 * @brief 更新单通道滤波状态（连续 3 次一致才更新 stable）
 */
static void update_channel(int ch)
{
    bool raw = read_raw_level(ch);

    if (raw == s_candidate[ch]) {
        if (s_count[ch] < DEBOUNCE_SAMPLES) {
            s_count[ch]++;
        }
    } else {
        s_candidate[ch] = raw;
        s_count[ch] = 1;
    }

    if (s_count[ch] >= DEBOUNCE_SAMPLES) {
        s_stable[ch] = s_candidate[ch];
    }
}

void sensor_init(void)
{
    uint64_t mask = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        mask |= (1ULL << s_pins[i]);
    }

    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,   /* 传感器无输出/白线时上拉为高（=白） */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    /* 初始化时读一次原始状态作为候选起点（丢弃、不触发状态变更），避免上电瞬间误判 */
    for (int i = 0; i < SENSOR_COUNT; i++) {
        s_candidate[i] = read_raw_level(i);
        s_count[i] = 1;
        s_stable[i] = s_candidate[i];
    }

    ESP_LOGI(TAG, "sensor init ok (GPIO8~12, black=low)");
}

bool sensor_read_raw(int ch)
{
    if (ch < 0 || ch >= SENSOR_COUNT) {
        ESP_LOGE(TAG, "read_raw: ch=%d out of range", ch);
        return false;
    }
    return read_raw_level(ch);
}

bool sensor_read(int ch)
{
    if (ch < 0 || ch >= SENSOR_COUNT) {
        ESP_LOGE(TAG, "read: ch=%d out of range", ch);
        return false;
    }
    update_channel(ch);
    return s_stable[ch];
}

uint8_t sensor_read_all(void)
{
    uint8_t bitmap = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        update_channel(i);
        if (s_stable[i]) {
            bitmap |= (uint8_t)(1u << i);
        }
    }
    return bitmap;
}

bool sensor_all_white(void)
{
    return (sensor_read_all() == 0x00);
}

bool sensor_all_black(void)
{
    return (sensor_read_all() == (uint8_t)((1u << SENSOR_COUNT) - 1));
}

void sensor_get_states(bool out[SENSOR_COUNT])
{
    if (out == NULL) {
        ESP_LOGE(TAG, "get_states: out is NULL");
        return;
    }
    for (int i = 0; i < SENSOR_COUNT; i++) {
        update_channel(i);
        out[i] = s_stable[i];
    }
}
