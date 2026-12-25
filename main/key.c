/**
 * @file key.c
 * @brief 4 按键处理（高电平触发，软件消抖，长短按事件）
 *
 * 内部 esp_timer 每 10ms 调用 key_update()。
 * 消抖：连续 KEY_DEBOUNCE_MS(50ms) / 10ms = 5 次采样一致才更新按下/释放。
 * 事件：按下瞬间回调一次(long_press=false)；持续按住超过
 *       KEY_LONG_PRESS_MS(2000ms) 再回调一次(long_press=true)；释放不回调。
 */
#include <stdint.h>
#include <stdbool.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"

#include "config.h"
#include "key.h"

static const char *TAG = "key";

#define KEY_COUNT               4
#define KEY_POLL_PERIOD_MS      10
#define KEY_DEBOUNCE_SAMPLES    (KEY_DEBOUNCE_MS / KEY_POLL_PERIOD_MS)  /* 5 */
#define LONG_PRESS_US           ((int64_t)KEY_LONG_PRESS_MS * 1000)

static const gpio_num_t s_pins[KEY_COUNT] = {
    PIN_KEY1,   /* 启动/暂停 */
    PIN_KEY2,   /* 停止/复位 */
    PIN_KEY3,   /* 校准模式 */
    PIN_KEY4,   /* 紧急停止 */
};

typedef struct {
    bool     candidate;      /* 候选电平 */
    uint8_t  count;          /* 候选电平连续次数 */
    bool     stable;         /* 消抖后电平 */
    bool     press_done;     /* 短按事件是否已回调 */
    bool     long_done;      /* 长按事件是否已回调 */
    int64_t  press_start_us; /* 按下时刻（esp_timer 微秒） */
} key_state_t;

static key_state_t   s_keys[KEY_COUNT];
static key_callback_t s_cb = NULL;
static esp_timer_handle_t s_timer = NULL;

static void key_timer_cb(void *arg)
{
    (void)arg;
    key_update();
}

void key_update(void)
{
    int64_t now_us = esp_timer_get_time();

    for (int i = 0; i < KEY_COUNT; i++) {
        key_state_t *k = &s_keys[i];
        bool raw = (gpio_get_level(s_pins[i]) == 1);

        /* ---- 消抖：连续 N 次一致才改变 stable ---- */
        if (raw == k->candidate) {
            if (k->count < KEY_DEBOUNCE_SAMPLES) {
                k->count++;
            }
        } else {
            k->candidate = raw;
            k->count = 1;
        }

        if (k->count >= KEY_DEBOUNCE_SAMPLES && k->stable != k->candidate) {
            k->stable = k->candidate;
            if (k->stable) {
                /* 刚确认按下 */
                k->press_start_us = now_us;
                k->press_done = false;
                k->long_done = false;
            }
            /* 释放：不回调 */
        }

        /* ---- 事件 ---- */
        if (k->stable) {
            if (!k->press_done) {
                k->press_done = true;
                if (s_cb != NULL) {
                    s_cb((key_id_t)i, false);
                }
            } else if (!k->long_done && (now_us - k->press_start_us) >= LONG_PRESS_US) {
                k->long_done = true;
                if (s_cb != NULL) {
                    s_cb((key_id_t)i, true);
                }
            }
        }
    }
}

void key_init(key_callback_t cb)
{
    s_cb = cb;

    uint64_t mask = 0;
    for (int i = 0; i < KEY_COUNT; i++) {
        mask |= (1ULL << s_pins[i]);
    }

    gpio_config_t io = {
        .pin_bit_mask   = mask,
        .mode           = GPIO_MODE_INPUT,
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_ENABLE,   /* 低电平常态，高电平触发 */
        .intr_type      = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    /* 初始化状态：以当前电平为候选，直接视为已稳定（避免上电误事件） */
    for (int i = 0; i < KEY_COUNT; i++) {
        s_keys[i].candidate = (gpio_get_level(s_pins[i]) == 1);
        s_keys[i].count     = KEY_DEBOUNCE_SAMPLES;
        s_keys[i].stable    = s_keys[i].candidate;
        s_keys[i].press_done = s_keys[i].stable;   /* 上电时已按住则不再补发短按 */
        s_keys[i].long_done  = true;
        s_keys[i].press_start_us = esp_timer_get_time();
    }

    esp_timer_create_args_t args = {
        .callback = key_timer_cb,
        .name     = "key",
    };
    esp_err_t err = esp_timer_create(&args, &s_timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "timer create failed: %s", esp_err_to_name(err));
        return;
    }

    err = esp_timer_start_periodic(s_timer, (uint64_t)KEY_POLL_PERIOD_MS * 1000u);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "timer start failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "key init ok (GPIO16/17/18/21, active high, debounce %dms)", KEY_DEBOUNCE_MS);
}

bool key_is_pressed(key_id_t key)
{
    if ((int)key < 0 || key >= KEY_MAX) {
        ESP_LOGE(TAG, "is_pressed: key=%d out of range", (int)key);
        return false;
    }
    return s_keys[key].stable;
}

uint8_t key_pressed_mask(void)
{
    uint8_t mask = 0;
    for (int i = 0; i < KEY_COUNT; i++) {
        if (s_keys[i].stable) {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}
