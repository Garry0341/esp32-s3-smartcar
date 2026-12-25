/**
 * @file servo.c
 * @brief 舵机控制（LEDC 50Hz PWM + 角度平滑插值，慢速移动）
 *
 * 角度 → 脉宽线性映射：0°=SERVO_PWM_MIN_MS(0.5ms)，180°=SERVO_PWM_MAX_MS(2.5ms)。
 * 平滑移动：内部 esp_timer 每 SERVO_MOVE_STEP_MS(15ms) 步进 SERVO_MOVE_STEP_ANGLE(2°)。
 */
#include <stdint.h>
#include <stdbool.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "config.h"
#include "servo.h"
#include "nvs_config.h"

static const char *TAG = "servo";

#define SERVO_MAX_ANGLE 180

#define LEDC_DUTY_RESOLUTION LEDC_TIMER_14_BIT   /* 14bit = 16384 */
#define LEDC_DUTY_MAX        ((1u << 14) - 1)    /* 16383 */

static SemaphoreHandle_t    s_mutex;
static esp_timer_handle_t   s_timer;
static bool                 s_timer_started = false;

static volatile int16_t s_current_angle;   /* 当前实际角度（由定时器回调更新） */
static volatile int16_t s_target_angle;    /* 目标角度 */
static volatile bool    s_busy;            /* 是否正在移动 */

/**
 * @brief 角度 → LEDC 占空比（duty）
 *        duty = 脉宽(ms) × 频率(Hz) / 1000 × 分辨率
 */
static uint32_t angle_to_duty(int16_t angle)
{
    float ms = SERVO_PWM_MIN_MS
             + (float)angle * (SERVO_PWM_MAX_MS - SERVO_PWM_MIN_MS) / (float)SERVO_MAX_ANGLE;
    uint32_t duty = (uint32_t)(ms * (float)SERVO_PWM_FREQ / 1000.0f * (float)LEDC_DUTY_MAX + 0.5f);
    if (duty > LEDC_DUTY_MAX) {
        duty = LEDC_DUTY_MAX;
    }
    return duty;
}

static void apply_duty(uint32_t duty)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

/**
 * @brief esp_timer 回调：每 tick 向目标靠近一步，到位即停
 */
static void servo_timer_cb(void *arg)
{
    (void)arg;

    /* 无阻塞拿锁：拿不到就跳过本 tick（互斥量持有时间极短；避免在 esp_timer
       任务里阻塞等待——若长期拿不到会卡死定时器任务，连带按键扫描停摆） */
    if (xSemaphoreTake(s_mutex, 0) != pdTRUE) {
        return;
    }

    int16_t cur = (int16_t)s_current_angle;
    int16_t tgt = (int16_t)s_target_angle;

    if (cur < tgt) {
        cur += SERVO_MOVE_STEP_ANGLE;
        if (cur > tgt) {
            cur = tgt;
        }
    } else if (cur > tgt) {
        cur -= SERVO_MOVE_STEP_ANGLE;
        if (cur < tgt) {
            cur = tgt;
        }
    }

    s_current_angle = cur;
    apply_duty(angle_to_duty(cur));

    if (cur == tgt) {
        s_busy = false;
        s_timer_started = false;
        if (esp_timer_is_active(s_timer)) {
            esp_timer_stop(s_timer);
        }
    }

    xSemaphoreGive(s_mutex);
}

void servo_init(void)
{
    /* 上电初始角度 = 抬起角度（servo_putdown：config.h 预定义 SERVO_PUTDOWN_ANGLE
       初值 90°，Web 也可调，重启后从 NVS 恢复）。直接在目标位置起振，避免
       上电从 0°（放下）平滑摆到 90° 的"动一下"；也避免取放货时序混乱。 */
    int16_t init_angle = (int16_t)g_params.servo_putdown;
    if (init_angle < 0)   init_angle = 0;
    if (init_angle > SERVO_MAX_ANGLE) init_angle = SERVO_MAX_ANGLE;

    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_DUTY_RESOLUTION,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = SERVO_PWM_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = angle_to_duty(init_angle),
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        ESP_LOGE(TAG, "failed to create mutex");
        return;
    }

    esp_timer_create_args_t args = {
        .callback = servo_timer_cb,
        .name     = "servo",
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_timer));

    /* 初始角度：抬起位（与 PWM 占空比一致，上电不动作） */
    s_current_angle = init_angle;
    s_target_angle  = init_angle;
    s_busy          = false;
    s_timer_started = false;

    ESP_LOGI(TAG, "servo init ok (GPIO%d, 50Hz, 14bit, init=%d)", PIN_SERVO, init_angle);
}

void servo_set_angle_async(int16_t angle_deg)
{
    if (angle_deg < 0) {
        angle_deg = 0;
    }
    if (angle_deg > SERVO_MAX_ANGLE) {
        angle_deg = SERVO_MAX_ANGLE;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    s_target_angle = angle_deg;

    if (!s_timer_started && (int16_t)s_current_angle != angle_deg) {
        s_busy          = true;
        s_timer_started = true;
        esp_timer_start_periodic(s_timer, (uint64_t)SERVO_MOVE_STEP_MS * 1000u);
    }

    xSemaphoreGive(s_mutex);
}

void servo_set_angle(int16_t angle_deg)
{
    servo_set_angle_async(angle_deg);

    /* 阻塞等待平滑到位 */
    while (servo_is_busy()) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void servo_update(void)
{
    /* 保留空实现（.h 要求符号存在）。
     * 角度插值由内部 esp_timer 驱动，无需外部周期调用。 */
}

int16_t servo_get_angle(void)
{
    return (int16_t)s_current_angle;
}

bool servo_is_busy(void)
{
    return s_busy;
}
