/**
 * @file line_follower.c
 * @brief 巡线：5 路光电加权重心偏差（-100~+100）+ PID 控制（自研，默认 PID 模式）
 */
#include "esp_log.h"
#include "esp_timer.h"
#include "line_follower.h"
#include "sensor.h"
#include "motor.h"
#include "config.h"

static const char *TAG = "line";

/* 权重：CH1(最左)=-2 ... CH5(最右)=+2 */
static const int8_t s_weight[SENSOR_COUNT] = { -2, -1, 0, +1, +2 };

static pid_params_t s_pid = { PID_KP_DEFAULT, PID_KI_DEFAULT, PID_KD_DEFAULT };
static float s_integral = 0.0f;
static int16_t s_prev_err = 0;
static uint32_t s_last_ms = 0;
static float s_corr_filt = 0.0f;   /* 修正量低通滤波（防离散跳变抖动） */
static uint32_t s_base_filt = 0;   /* base 斜坡平滑（防速度突变） */

/* 每帧（10ms 控制周期）base 最大变化量：从 3200 降到 70%≈2240 约 6 帧 ≈ 60ms */
#define BASE_RAMP_STEP 150

void line_follower_init(void)
{
    s_pid.kp = PID_KP_DEFAULT;
    s_pid.ki = PID_KI_DEFAULT;
    s_pid.kd = PID_KD_DEFAULT;
    s_integral = 0.0f;
    s_prev_err = 0;
    s_last_ms = 0;
    ESP_LOGI(TAG, "line_follower init, PID: kp=%.2f ki=%.2f kd=%.2f",
             (double)s_pid.kp, (double)s_pid.ki, (double)s_pid.kd);
}

void line_follower_set_pid(float kp, float ki, float kd)
{
    s_pid.kp = kp;
    s_pid.ki = ki;
    s_pid.kd = kd;
    s_integral = 0.0f;
    s_prev_err = 0;
    s_corr_filt = 0.0f;
}

pid_params_t line_follower_get_pid(void)
{
    return s_pid;
}

int16_t line_follower_calc_error(const bool states[SENSOR_COUNT])
{
    int16_t sum = 0;
    int16_t n = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (states[i]) {
            sum += s_weight[i];
            n++;
        }
    }
    if (n == 0) return 0;          /* 全白：丢线，偏差归零 */
    return (int16_t)(sum * 50 / n); /* 归一化 -100 ~ +100（>0 线偏右） */
}

int16_t line_follower_pid(int16_t error, uint32_t dt_ms)
{
    if (dt_ms == 0) dt_ms = 1;
    float dt = (float)dt_ms / 1000.0f;

    float out = s_pid.kp * (float)error + s_pid.kd * (float)(error - s_prev_err) / dt;

    if (s_pid.ki > 0.0f) {
        /* 条件积分：只有小偏差（贴线）时才累计，弯道/大偏差不积分且清零残留——
           否则转弯时积分一路累加，出弯后残留继续推车 → 冲出线。 */
        if (error > -50 && error < 50) {
            s_integral += (float)error * dt;
            if (s_integral > 100.0f) s_integral = 100.0f;
            if (s_integral < -100.0f) s_integral = -100.0f;
            out += s_pid.ki * s_integral;
        } else {
            s_integral = 0.0f;
        }
    } else {
        s_integral = 0.0f;
    }
    s_prev_err = error;

    if (out > 3200.0f) out = 3200.0f;
    if (out < -3200.0f) out = -3200.0f;
    return (int16_t)out;
}

void line_follower_run(uint32_t base_freq_hz, uint32_t *out_left_freq, uint32_t *out_right_freq)
{
    bool states[SENSOR_COUNT];
    sensor_get_states(states);

    int16_t err = line_follower_calc_error(states);

    /* 丢线保持：5 路全白（线丢失）时保持上次偏差方向继续修正，主动找回线，
       避免 err=0 直行冲出去。若首次即全白则维持直行。 */
    bool all_white = !states[0] && !states[1] && !states[2] && !states[3] && !states[4];
    if (all_white && s_prev_err != 0) {
        err = s_prev_err;
    }

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t dt = (s_last_ms == 0) ? 50 : (now_ms - s_last_ms);
    s_last_ms = now_ms;

    int16_t corr = line_follower_pid(err, dt);

    /* 修正量一阶低通滤波：5 路数字传感器 err 只有离散值(0/±25/…/±100)，
       直接输出会让 L/R 频率每次跳 100~400Hz → 电机转速突变 → 车一抖一抖。
       滤波系数 0.25（时间常数≈37ms）：平滑过渡又不明显滞后。 */
    s_corr_filt += 0.25f * ((float)corr - s_corr_filt);
    corr = (int16_t)s_corr_filt;

    /* 修正量限幅 ±300：Kp 大时 err=50 → 修正过猛差速 8:1（内轮几乎停转），
       弯道容易转过冲出线边。限幅后最大差速 4:1，转弯温和；
       直线 err≤25 → corr≤195 不受影响（Kp 甜点保留）。 */
    if (corr > 300)  corr = 300;
    if (corr < -300) corr = -300;

    /* 弯道降速：仅对高速生效（≥1000Hz 时大弯降速，传感器扫过更密、控制更平滑）。
       低速（如校准 500Hz）已足够稳，不再降速——否则越调越慢。
       丢线保持时 err=上次偏差，高速丢线同样降速找回，防冲出去。 */
    uint32_t target_base = base_freq_hz;
    if (base_freq_hz >= 1000) {
        int abs_err = (err < 0) ? -err : err;
        if (abs_err >= 75) {
            target_base = base_freq_hz * 7 / 10;        /* 大偏差：降到 70% */
        } else if (abs_err >= 50) {
            target_base = base_freq_hz * 85 / 100;      /* 中偏差：降到 85% */
        }
    }

    /* base 斜坡平滑：每帧最多变化 BASE_RAMP_STEP，降速/提速都是渐变（无突变），
       配合弯道预判降速（drive_until 传入的 base 已降）整体平滑过渡 */
    if (s_base_filt == 0) {
        s_base_filt = target_base;   /* 首次调用直接对齐 */
    } else {
        int32_t d = (int32_t)target_base - (int32_t)s_base_filt;
        if (d > (int32_t)BASE_RAMP_STEP)      s_base_filt += BASE_RAMP_STEP;
        else if (d < -(int32_t)BASE_RAMP_STEP) s_base_filt -= BASE_RAMP_STEP;
        else                                    s_base_filt = target_base;
    }
    uint32_t base = s_base_filt;

    /* 线偏右(err>0)→车向右修正→右轮慢、左轮快；上下限均钳制（上限防高速丢步） */
    int32_t l = (int32_t)base + corr;
    int32_t r = (int32_t)base - corr;
    if (l < (int32_t)MOTOR_MIN_SPEED) l = MOTOR_MIN_SPEED;
    if (r < (int32_t)MOTOR_MIN_SPEED) r = MOTOR_MIN_SPEED;
    if (l > (int32_t)MOTOR_MAX_SPEED) l = MOTOR_MAX_SPEED;
    if (r > (int32_t)MOTOR_MAX_SPEED) r = MOTOR_MAX_SPEED;

    *out_left_freq = (uint32_t)l;
    *out_right_freq = (uint32_t)r;
}
