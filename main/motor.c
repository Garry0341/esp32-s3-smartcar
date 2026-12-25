/**
 * @file motor.c
 * @brief 双步进电机 RMT 驱动：梯形加减速（分段线性，平滑无急动）、
 *        位置模式（固定脉冲）与持续模式（巡线差速，可实时调频）、int32 脉冲计数
 *
 * 硬件：TMC2225 STEP/DIR；两电机 EN 并联共用 GPIO3（低电平使能）；
 *       左 STEP=GPIO1/DIR=GPIO2，右 STEP=GPIO4/DIR=GPIO5。
 */
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "motor.h"
#include "nvs_config.h"   /* g_params：Web 可调参数（转向脉冲/加速度） */
#include "config.h"

static const char *TAG = "motor";

/* 加减速轨迹按段生成（段内恒频，段间按加速度斜率调整），段越小越平滑 */
#define TRAJ_SEG_PULSES   50
/* 单次行程最大脉冲数（symbol 数组放 PSRAM） */
#define MAX_TRAJ_PULSES   200000
/* 持续驱动模式：每段 64 脉冲（回调续发，段间可换频、计数） */
#define CONT_SEG_LEN      64

/* DIR 极性：高=前进。若实机接线相反，改这里即可 */
#define DIR_FORWARD_LEVEL   1
#define DIR_BACKWARD_LEVEL  0

/* 左/右轮"前进"电平：左右电机镜像安装（前进时右正转/左反转），
   用 MOTOR_LEFT_DIR_REVERSE / MOTOR_RIGHT_DIR_REVERSE 按实测方向补偿。 */
static inline int fwd_level(motor_side_t side)
{
    int lvl = DIR_FORWARD_LEVEL;
#if MOTOR_LEFT_DIR_REVERSE
    if (side == MOTOR_LEFT) lvl = !lvl;
#endif
#if MOTOR_RIGHT_DIR_REVERSE
    if (side == MOTOR_RIGHT) lvl = !lvl;
#endif
    return lvl;
}

/* 事件位 */
#define EVT_LEFT_DONE    BIT0
#define EVT_RIGHT_DONE   BIT1
#define EVT_MOTOR_STOP   BIT2
#define EVT_CONT_STOPPED BIT3

typedef struct {
    rmt_channel_handle_t tx_ch;
    rmt_encoder_handle_t enc;
    gpio_num_t dir_pin;
    uint32_t done_bit;
    bool enabled;               /* RMT 通道是否 enable（rmt_disable 后需重新 enable） */
    volatile int32_t pos;       /* 累计脉冲（带符号） */
    volatile int32_t pending;   /* 本次传输脉冲数（完成后累加） */
    volatile uint32_t done_cnt; /* 传输完成次数（ISR 递增；wait_done 用计数判断，避免事件位清除陷阱） */
    volatile bool running;
    /* 持续驱动 */
    volatile bool cont_mode;
    volatile bool stop_cont;
    volatile uint32_t cont_freq;
} motor_chan_t;

static motor_chan_t s_motor[MOTOR_MAX];
static rmt_symbol_word_t s_cont_sym[MOTOR_MAX][CONT_SEG_LEN];
static EventGroupHandle_t s_evt;
static bool s_init = false;
static volatile bool s_estop_latch = false;   /* 急停锁存：置位后拒绝一切电机运动，motor_resume() 清除 */

/* RMT v5.3 无 rmt_tx_stop：停止传输用 rmt_disable，再次使用前需 rmt_enable */
static void chan_stop(motor_chan_t *m)
{
    if (m->enabled) {
        rmt_disable(m->tx_ch);
        m->enabled = false;
    }
}

static void chan_start(motor_chan_t *m)
{
    if (!m->enabled) {
        ESP_ERROR_CHECK(rmt_enable(m->tx_ch));
        m->enabled = true;
    }
}

/* ---------------- 轨迹生成 ---------------- */

/** 从当前频率减速到 fmin 所需脉冲数：(f² - fmin²) / (2a) */
static int32_t decel_pulses(float freq, float fmin, float accel)
{
    return (int32_t)((freq * freq - fmin * fmin) / (2.0f * accel));
}

static inline void fill_tone(rmt_symbol_word_t *sym, uint32_t half_us)
{
    sym->level0 = 1;
    sym->duration0 = half_us;
    sym->level1 = 0;
    sym->duration1 = half_us;
}

/**
 * 生成梯形加减速 RMT symbol 数组（1 脉冲 = 1 symbol）
 * @param pulses_abs 总脉冲数（正数）
 * @param cruise     巡航频率 Hz
 * @param accel      加速度 Hz/s
 * @param fmin       最低频率 Hz
 * @param out_len    输出 symbol 数
 * @return 数组指针（PSRAM），用完 free；失败返回 NULL
 */
static rmt_symbol_word_t *build_traj(int32_t pulses_abs, uint32_t cruise, uint32_t accel,
                                uint32_t fmin, size_t *out_len)
{
    if (pulses_abs <= 0 || pulses_abs > MAX_TRAJ_PULSES) {
        ESP_LOGE(TAG, "traj pulses out of range: %d", (int)pulses_abs);
        return NULL;
    }
    /* 频率统一钳制到安全区间（位置模式与连续模式一致，防高速丢步） */
    if (cruise > MOTOR_MAX_SPEED) cruise = MOTOR_MAX_SPEED;
    if (cruise < fmin) cruise = fmin;
    size_t len = (size_t)pulses_abs;
    rmt_symbol_word_t *sym = heap_caps_malloc(len * sizeof(rmt_symbol_word_t),
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!sym) {
        /* PSRAM 分配失败：降级到内部 RAM（短行程可用），仍失败才报错返回 */
        sym = heap_caps_malloc(len * sizeof(rmt_symbol_word_t),
                               MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!sym) {
        ESP_LOGE(TAG, "traj malloc fail (%u symbols)", (unsigned)len);
        return NULL;
    }

    float freq = (float)fmin;
    float f_cruise = (float)(cruise ? cruise : fmin);
    float f_accel = (float)(accel ? accel : 100.0f);
    float f_minf = (float)fmin;
    int32_t remain = pulses_abs;
    size_t idx = 0;

    while (remain > 0) {
        int32_t seg = (remain > TRAJ_SEG_PULSES) ? TRAJ_SEG_PULSES : remain;
        bool decel = (remain <= decel_pulses(freq, f_minf, f_accel));

        uint32_t half = (uint32_t)(1000000.0f / (2.0f * freq));
        if (half < 1) half = 1;
        for (int32_t i = 0; i < seg; i++) {
            fill_tone(&sym[idx++], half);
        }
        remain -= seg;

        /* 段末按加速度斜率更新频率 */
        float dt = (float)seg / freq;
        if (decel) {
            freq -= f_accel * dt;
            if (freq < f_minf) freq = f_minf;
        } else if (freq < f_cruise) {
            freq += f_accel * dt;
            if (freq > f_cruise) freq = f_cruise;
        }
    }
    *out_len = len;
    return sym;
}

/* ---------------- RMT 回调 ---------------- */

/** ISR 安全：按当前 cont_freq 续发一段 64 脉冲（纯整数运算） */
static inline void IRAM_ATTR cont_restart(motor_chan_t *m)
{
    uint32_t f = m->cont_freq;
    if (f < MOTOR_MIN_SPEED) f = MOTOR_MIN_SPEED;
    if (f > MOTOR_MAX_SPEED) f = MOTOR_MAX_SPEED;   /* 防高速丢步 */
    uint32_t half = 500000u / f;   /* 500000 = 1e6 / 2 */
    if (half < 1) half = 1;
    rmt_symbol_word_t *sym = (m->done_bit == EVT_LEFT_DONE) ? s_cont_sym[MOTOR_LEFT]
                                                       : s_cont_sym[MOTOR_RIGHT];
    for (int i = 0; i < CONT_SEG_LEN; i++) {
        sym[i].level0 = 1;
        sym[i].duration0 = half;
        sym[i].level1 = 0;
        sym[i].duration1 = half;
    }
    rmt_transmit(m->tx_ch, m->enc, sym, CONT_SEG_LEN * sizeof(rmt_symbol_word_t),
                 &(rmt_transmit_config_t){ .loop_count = 0, .flags = { .eot_level = 0 } });
    m->pending = CONT_SEG_LEN;
}

static bool IRAM_ATTR tx_done_cb(rmt_channel_handle_t ch,
                                 const rmt_tx_done_event_data_t *edata, void *ctx)
{
    motor_chan_t *m = (motor_chan_t *)ctx;
    m->pos += m->pending;
    m->done_cnt++;
    BaseType_t hpw = pdFALSE;

    if (m->cont_mode) {
        if (m->stop_cont) {
            m->cont_mode = false;
            m->running = false;
            m->pending = 0;
            xEventGroupSetBitsFromISR(s_evt, EVT_CONT_STOPPED | m->done_bit, &hpw);
        } else {
            cont_restart(m);   /* 保持 running，续发下一段 */
            if (hpw == pdTRUE) portYIELD_FROM_ISR(hpw);
            return true;
        }
    } else {
        m->pending = 0;
        m->running = false;
        xEventGroupSetBitsFromISR(s_evt, m->done_bit, &hpw);
    }
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR(hpw);
    }
    return true;
}

/* ---------------- 内部发送 ---------------- */

static void start_tx(motor_chan_t *m, rmt_symbol_word_t *sym, size_t len,
                     int32_t signed_pulses, int dir_level)
{
    if (s_estop_latch) return;   /* 急停锁存：拒绝启动新传输（电机保持静止） */
    chan_start(m);
    gpio_set_level(m->dir_pin, dir_level);
    m->pending = signed_pulses;
    m->running = true;
    rmt_transmit_config_t cfg = {
        .loop_count = 0,
        .flags = { .eot_level = 0 },
    };
    ESP_ERROR_CHECK(rmt_transmit(m->tx_ch, m->enc, sym, len * sizeof(rmt_symbol_word_t), &cfg));
}

/**
 * 阻塞等待 n 个通道传输完成（或被急停打断）。
 * 用「完成计数」判断而非事件位按次清除：双轮同时完成时
 * xEventGroupWaitBits(xClearOnExit=pdTRUE) 会把两个位一起清掉，
 * 导致第二次等待永久阻塞——计数方案彻底规避该死锁。
 * 入口先丢弃上一次急停遗留的 EVT_MOTOR_STOP 位：否则位置移动会
 * 因残留位瞬间返回，导致 sym 缓冲区在传输未完成时被 free（UAF）。
 */
static void wait_done(int n)
{
    /* 丢弃上一次急停/持续模式遗留的事件位（本次移动期间新急停仍会被置位捕获） */
    xEventGroupClearBits(s_evt, EVT_LEFT_DONE | EVT_RIGHT_DONE | EVT_MOTOR_STOP);
    uint32_t base_l = s_motor[MOTOR_LEFT].done_cnt;
    uint32_t base_r = s_motor[MOTOR_RIGHT].done_cnt;

    for (;;) {
        uint32_t done = (s_motor[MOTOR_LEFT].done_cnt - base_l)
                      + (s_motor[MOTOR_RIGHT].done_cnt - base_r);
        if (done >= (uint32_t)n) {
            return;   /* 全部完成 */
        }
        EventBits_t bits = xEventGroupWaitBits(s_evt,
                                               EVT_LEFT_DONE | EVT_RIGHT_DONE | EVT_MOTOR_STOP,
                                               pdTRUE, pdFALSE, pdMS_TO_TICKS(100));
        if (bits & EVT_MOTOR_STOP) {
            return; /* 被紧急停止打断（电机已 chan_stop，不会再读 sym，free 安全） */
        }
    }
}

/* ---------------- 对外接口 ---------------- */

void motor_init(void)
{
    if (s_init) return;
    s_evt = xEventGroupCreate();

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_STEP_LEFT) | (1ULL << PIN_DIR_LEFT) |
                        (1ULL << PIN_EN_MOTORS) | (1ULL << PIN_STEP_RIGHT) |
                        (1ULL << PIN_DIR_RIGHT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    const gpio_num_t step_pins[MOTOR_MAX] = { PIN_STEP_LEFT, PIN_STEP_RIGHT };
    const gpio_num_t dir_pins[MOTOR_MAX]  = { PIN_DIR_LEFT, PIN_DIR_RIGHT };
    const uint32_t done_bits[MOTOR_MAX]   = { EVT_LEFT_DONE, EVT_RIGHT_DONE };

    for (int i = 0; i < MOTOR_MAX; i++) {
        motor_chan_t *m = &s_motor[i];
        m->dir_pin = dir_pins[i];
        m->done_bit = done_bits[i];
        m->pos = 0;
        m->pending = 0;
        m->done_cnt = 0;
        m->running = false;
        m->cont_mode = false;
        m->stop_cont = false;
        m->cont_freq = MOTOR_CRUISE_SPEED;

        rmt_tx_channel_config_t tc = {
            .gpio_num = step_pins[i],
            .clk_src = RMT_CLK_SRC_DEFAULT,
            .resolution_hz = 1000000,      /* 1 us/tick */
            .mem_block_symbols = 64,
            .trans_queue_depth = 4,
            .flags = { .invert_out = false, .with_dma = false },
        };
        ESP_ERROR_CHECK(rmt_new_tx_channel(&tc, &m->tx_ch));

        rmt_copy_encoder_config_t ec;
        ESP_ERROR_CHECK(rmt_new_copy_encoder(&ec, &m->enc));

        rmt_tx_event_callbacks_t cbs = { .on_trans_done = tx_done_cb };
        ESP_ERROR_CHECK(rmt_tx_register_event_callbacks(m->tx_ch, &cbs, m));

        ESP_ERROR_CHECK(rmt_enable(m->tx_ch));
        m->enabled = true;
    }

    gpio_set_level(PIN_EN_MOTORS, 1);   /* 上电禁用（高电平）；有动作时才使能——省电/电机不发热 */
    s_init = true;
    ESP_LOGI(TAG, "motor init ok (EN shared GPIO%d, disabled until first move)", PIN_EN_MOTORS);
}

void motor_enable(bool enable)
{
    if (!s_init) return;
    gpio_set_level(PIN_EN_MOTORS, enable ? 0 : 1);
}

void motor_move_pulses(motor_side_t side, int32_t pulses, uint32_t freq_hz)
{
    if (!s_init || pulses == 0 || s_estop_latch) return;
    size_t len = 0;
    rmt_symbol_word_t *sym = build_traj(pulses < 0 ? -pulses : pulses, freq_hz,
                                        g_params.accel_rate, MOTOR_MIN_SPEED, &len);
    if (!sym) return;
    int dir = (pulses > 0) ? fwd_level(side) : !fwd_level(side);
    motor_enable(true);                      /* 有动作才使能 */
    start_tx(&s_motor[side], sym, len, pulses, dir);
    wait_done(1);
    free(sym);
    motor_enable(false);                     /* 动作结束禁用 */
}

void motor_move_differential(int32_t left_pulses, int32_t right_pulses,
                             uint32_t left_freq, uint32_t right_freq)
{
    if (!s_init || s_estop_latch) return;
    if (left_pulses == 0 && right_pulses == 0) return;

    rmt_symbol_word_t *sl = NULL, *sr = NULL;
    size_t ll = 0, lr = 0;

    if (left_pulses) {
        sl = build_traj(left_pulses < 0 ? -left_pulses : left_pulses, left_freq,
                        g_params.accel_rate, MOTOR_MIN_SPEED, &ll);
        if (!sl) return;
    }
    if (right_pulses) {
        sr = build_traj(right_pulses < 0 ? -right_pulses : right_pulses, right_freq,
                        g_params.accel_rate, MOTOR_MIN_SPEED, &lr);
        if (!sr) {
            free(sl);
            return;
        }
    }

    int ntx = 0;
    if (sl) {
        start_tx(&s_motor[MOTOR_LEFT], sl, ll, left_pulses,
                 left_pulses > 0 ? fwd_level(MOTOR_LEFT) : !fwd_level(MOTOR_LEFT));
        ntx++;
    }
    if (sr) {
        start_tx(&s_motor[MOTOR_RIGHT], sr, lr, right_pulses,
                 right_pulses > 0 ? fwd_level(MOTOR_RIGHT) : !fwd_level(MOTOR_RIGHT));
        ntx++;
    }
    motor_enable(true);                      /* 有动作才使能 */
    wait_done(ntx);

    if (sl) free(sl);
    if (sr) free(sr);
    motor_enable(false);                     /* 动作结束禁用 */
}

void motor_move_straight(int32_t pulses, uint32_t cruise_freq_hz)
{
    motor_move_differential(pulses, pulses, cruise_freq_hz, cruise_freq_hz);
}

void motor_start_drive(uint32_t left_freq, uint32_t right_freq)
{
    if (!s_init || s_estop_latch) return;
    xEventGroupClearBits(s_evt, EVT_CONT_STOPPED | EVT_MOTOR_STOP);
    motor_enable(true);                      /* 持续驱动：使能 */
    uint32_t freqs[MOTOR_MAX] = { left_freq, right_freq };
    for (int i = 0; i < MOTOR_MAX; i++) {
        motor_chan_t *m = &s_motor[i];
        if (freqs[i] < MOTOR_MIN_SPEED) freqs[i] = MOTOR_MIN_SPEED;
        if (freqs[i] > MOTOR_MAX_SPEED) freqs[i] = MOTOR_MAX_SPEED;
        m->cont_freq = freqs[i];
        m->stop_cont = false;
        m->cont_mode = true;
        m->running = true;
        gpio_set_level(m->dir_pin, fwd_level((motor_side_t)i));
        chan_start(m);   /* stop_drive 后需重新 enable */
    }
    cont_restart(&s_motor[MOTOR_LEFT]);
    cont_restart(&s_motor[MOTOR_RIGHT]);
}

void motor_set_drive_freqs(uint32_t left_freq, uint32_t right_freq)
{
    if (!s_init) return;
    if (left_freq < MOTOR_MIN_SPEED) left_freq = MOTOR_MIN_SPEED;
    if (right_freq < MOTOR_MIN_SPEED) right_freq = MOTOR_MIN_SPEED;
    if (left_freq > MOTOR_MAX_SPEED) left_freq = MOTOR_MAX_SPEED;
    if (right_freq > MOTOR_MAX_SPEED) right_freq = MOTOR_MAX_SPEED;
    s_motor[MOTOR_LEFT].cont_freq = left_freq;   /* 当前段仍用旧频，下一段生效（平滑过渡） */
    s_motor[MOTOR_RIGHT].cont_freq = right_freq;
}

/* 停止两通道（持续/位置模式通用）：强制 chan_stop + 清状态 + 唤醒等待者 + 禁用 EN。
   注意：这里不设置急停锁存——普通停止(motor_stop_drive)不应锁存，
   只有急停(motor_emergency_stop)才锁存（由调用方设置）。 */
static void stop_all_channels(void)
{
    for (int i = 0; i < MOTOR_MAX; i++) {
        s_motor[i].stop_cont = true;
        s_motor[i].cont_mode = false;
        chan_stop(&s_motor[i]);        /* v5.3 无 rmt_tx_stop，用 disable 强制停 */
        s_motor[i].running = false;
        s_motor[i].pending = 0;
    }
    xEventGroupSetBits(s_evt, EVT_MOTOR_STOP | EVT_CONT_STOPPED);   /* 唤醒等待者 */
    motor_enable(false);                     /* 停止后禁用（省电/防发热） */
}

void motor_resume(void)
{
    s_estop_latch = false;
}

bool motor_is_estop_latched(void)
{
    return s_estop_latch;
}

void motor_stop_drive(void)
{
    if (!s_init) return;
    stop_all_channels();
}

void motor_smooth_stop(void)
{
    if (!s_init) return;
    /* 持续模式斜坡降频到最低速（每 10ms 降 200Hz），让车滑行减速；
       到 MIN 后再停（正常停止，不锁存急停）。避免路口/停车点急停冲击。 */
    for (;;) {
        uint32_t l = s_motor[MOTOR_LEFT].cont_freq;
        uint32_t r = s_motor[MOTOR_RIGHT].cont_freq;
        bool at_min_l = (l <= MOTOR_MIN_SPEED);
        bool at_min_r = (r <= MOTOR_MIN_SPEED);
        if (!at_min_l) l -= 200;
        if (!at_min_r) r -= 200;
        motor_set_drive_freqs(l, r);
        if (at_min_l && at_min_r) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(60));   /* 让最低频段发完，避免最后一段被截断 */
    stop_all_channels();
}

void motor_turn(int16_t angle_deg)
{
    if (!s_init || angle_deg == 0 || s_estop_latch) return;
    /* 使用 Web 可调参数（g_params.turn_90 / turn_180），90°/180° 精确取值，其余按 90° 比例 */
    int32_t a = (angle_deg < 0) ? -angle_deg : angle_deg;
    int32_t p;
    if (a >= 175) {
        p = g_params.turn_180;
    } else if (a >= 85) {
        p = g_params.turn_90;
    } else {
        p = (int32_t)((float)g_params.turn_90 * (float)a / 90.0f);
    }
    /* 转向速度用 Web 可调的定位速度（park_speed） */
    if (angle_deg > 0) {
        motor_move_differential(p, -p, g_params.park_speed, g_params.park_speed);   /* 顺时针 */
    } else {
        motor_move_differential(-p, p, g_params.park_speed, g_params.park_speed);   /* 逆时针 */
    }
}

void motor_emergency_stop(void)
{
    if (!s_init) return;
    s_estop_latch = true;   /* 急停锁存：后续电机运动一律拒绝，直到 motor_resume() */
    stop_all_channels();
}

int32_t motor_get_position(motor_side_t side)
{
    return s_motor[side].pos;
}

void motor_reset_position(void)
{
    s_motor[MOTOR_LEFT].pos = 0;
    s_motor[MOTOR_RIGHT].pos = 0;
}

bool motor_is_busy(void)
{
    return s_motor[MOTOR_LEFT].running || s_motor[MOTOR_RIGHT].running;
}
