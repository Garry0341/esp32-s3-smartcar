/**
 * @file adc.c
 * @brief 电池电压检测（ADC1_CH5 / GPIO6，5 倍分压；仅显示电量，不保护）
 *
 * 使用 ESP-IDF v5.x oneshot ADC API：
 *   adc_oneshot_new_unit + adc_oneshot_config_channel + adc_oneshot_read
 * 衰减 12dB（即"11dB"量程档，ESP-IDF v5.x 枚举为 ADC_ATTEN_DB_12），12bit。
 */
#include <stdint.h>

#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"

#include "config.h"
#include "adc.h"

static const char *TAG = "adc";

#define ADC_READ_SAMPLES  16

static adc_oneshot_unit_handle_t s_adc_handle = NULL;

void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &s_adc_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(err));
        return;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,   /* 11dB 量程档 */
        .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_5, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "adc init ok (GPIO%d, ADC1_CH5, atten 12dB, 12bit)", PIN_ADC_VOLTAGE);
}

float adc_read_battery_voltage(void)
{
    if (s_adc_handle == NULL) {
        ESP_LOGE(TAG, "read: adc not initialized");
        return 0.0f;
    }

    int32_t sum = 0;
    int ok = 0;
    for (int i = 0; i < ADC_READ_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, ADC_CHANNEL_5, &raw) == ESP_OK) {
            sum += raw;
            ok++;
        }
    }

    if (ok == 0) {
        ESP_LOGE(TAG, "read: all adc samples failed");
        return 0.0f;
    }

    float avg = (float)sum / (float)ok;
    /* 电池电压 = ADC 平均 / 4095 × 3.3V × 分压比 */
    float voltage = avg / 4095.0f * 3.3f * ADC_VOLTAGE_DIVIDER;
    return voltage;
}

uint8_t adc_battery_level(void)
{
    float v = adc_read_battery_voltage();

    /* 12.6V=5 格，7.4V=0 格，线性映射，clamp 到 0~5 */
    float frac = (v - BATTERY_ZERO_VOLTAGE) / (BATTERY_FULL_VOLTAGE - BATTERY_ZERO_VOLTAGE);
    if (frac < 0.0f) {
        frac = 0.0f;
    }
    if (frac > 1.0f) {
        frac = 1.0f;
    }

    float level = frac * (float)BATTERY_LEVELS;
    uint8_t lv = (uint8_t)(level + 0.5f);
    if (lv > (uint8_t)BATTERY_LEVELS) {
        lv = (uint8_t)BATTERY_LEVELS;
    }
    return lv;
}
