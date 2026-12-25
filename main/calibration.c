/**
 * @file calibration.c
 * @brief 自动校准：慢速巡线一圈，记录十字路口/T 字路口/整圈脉冲，存 NVS
 *
 * 流程：出停泊区→右转进环线→慢速巡线
 *       → 记录第一个十字路口（全黑）→ 记录第一个 T 字路口
 *       → 再次检测到 T 字路口（回到起点）→ 整圈脉冲 = 该位置 → 保存
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "calibration.h"
#include "sensor.h"
#include "motor.h"
#include "intersection.h"
#include "line_follower.h"
#include "nvs_config.h"   /* g_params.calib_speed（Web 可调） */
#include "web_server.h"   /* 记录事件弹窗通知 */
#include "config.h"

static const char *TAG = "calib";
static const char *NVS_NS = "calib";
static const char *NVS_KEY = "data";

calib_data_t g_calib = {
    .lap_pulses = LAP_PULSES_DEFAULT,
    .cross_pulses = CROSS_PULSES_DEFAULT,
    .t_pulses = T_PULSES_DEFAULT,
    .crc = 0,
};

/* 简单校验和（XOR 各字段字节），防结构版本错乱 */
static uint32_t calib_crc(const calib_data_t *d)
{
    const uint8_t *p = (const uint8_t *)d;
    uint32_t c = 0x5A5A5A5A;
    for (size_t i = 0; i < sizeof(*d) - sizeof(d->crc); i++) {
        c = (c << 1) | (c >> 31);
        c ^= p[i];
    }
    return c;
}

void calibration_load(calib_data_t *out)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(*out);
        if (nvs_get_blob(h, NVS_KEY, out, &len) == ESP_OK && len == sizeof(*out)) {
            if (calib_crc(out) != out->crc) {
                ESP_LOGW(TAG, "calib crc mismatch, use defaults");
            } else {
                g_calib = *out;
                nvs_close(h);
                ESP_LOGI(TAG, "loaded: lap=%d cross=%d t=%d",
                         (int)out->lap_pulses, (int)out->cross_pulses, (int)out->t_pulses);
                return;
            }
        }
        nvs_close(h);
    }
    *out = g_calib;   /* 无数据/校验失败：用默认值 */
    ESP_LOGW(TAG, "no calib data, use defaults");
}

void calibration_save(const calib_data_t *data)
{
    nvs_handle_t h;
    calib_data_t d = *data;
    d.crc = calib_crc(&d);   /* 填真实校验和 */
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t e = nvs_set_blob(h, NVS_KEY, &d, sizeof(d));
        if (e == ESP_OK) e = nvs_commit(h);
        nvs_close(h);
        if (e == ESP_OK) {
            g_calib = d;
            ESP_LOGI(TAG, "saved: lap=%d cross=%d t=%d",
                     (int)d.lap_pulses, (int)d.cross_pulses, (int)d.t_pulses);
        } else {
            ESP_LOGE(TAG, "save fail: %s", esp_err_to_name(e));
        }
    }
}

/* 差动右转 90°（动作 6）：圆弧差动，结构固定写死脉冲 4179/597；
   快轮（左轮）速度 = arc_speed_mms(mm/s) × 15.2 脉冲/mm，内轮 = 外轮 / ARC_RATIO */
void action_arc_right(void)
{
    uint32_t left_hz = (uint32_t)(g_params.arc_speed_mms * PULSES_PER_MM);
    if (left_hz < MOTOR_MIN_SPEED) left_hz = MOTOR_MIN_SPEED;
    if (left_hz > MOTOR_MAX_SPEED) left_hz = MOTOR_MAX_SPEED;
    uint32_t right_hz = left_hz / ARC_RATIO;
    if (right_hz < MOTOR_MIN_SPEED) right_hz = MOTOR_MIN_SPEED;

    uint32_t accel_bk = g_params.accel_rate;
    g_params.accel_rate = ARC_ACCEL;
    ESP_LOGI(TAG, "arc right: L=%d@%lu R=%d@%lu (fast=%u mm/s)",
             (int)ARC_LEFT_PULSES, (unsigned long)left_hz,
             (int)ARC_RIGHT_PULSES, (unsigned long)right_hz,
             (unsigned)g_params.arc_speed_mms);
    motor_move_differential(ARC_LEFT_PULSES, ARC_RIGHT_PULSES, left_hz, right_hz);
    g_params.accel_rate = accel_bk;
}

bool calibration_exit_parking(uint32_t spd)
{
    ESP_LOGI(TAG, "exit parking, drive until all-black");
    motor_start_drive(spd, spd);
    bool black_line = false;
    uint32_t t_black0 = (uint32_t)(esp_timer_get_time() / 1000);
    while (!black_line) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (motor_is_estop_latched()) {
            motor_stop_drive();
            ESP_LOGW(TAG, "exit aborted (estop)");
            return false;
        }
        bool st[SENSOR_COUNT];
        sensor_get_states(st);
        black_line = st[0] && st[1] && st[2] && st[3] && st[4];
        if ((uint32_t)(esp_timer_get_time() / 1000) - t_black0 > 30000) {
            motor_stop_drive();
            ESP_LOGE(TAG, "exit fail: no black line in 30s (S[%d%d%d%d%d])",
                     st[0], st[1], st[2], st[3], st[4]);
            return false;
        }
    }
    /* 平滑停车（斜坡降频，无急停冲击），随后圆弧右转汇入 */
    motor_smooth_stop();
    ESP_LOGI(TAG, "black line hit, arc right join into loop");
    action_arc_right();

    motor_reset_position();
    ESP_LOGI(TAG, "origin reset, loop run start");
    return true;
}

/**
 * 慢速巡线一圈并记录关键脉冲
 * @param out 输出校准结果
 * @return true=成功（回到起点并保存）
 */
bool calibration_run(calib_data_t *out)
{
    ESP_LOGI(TAG, "calibration start");
    memset(out, 0, sizeof(*out));   /* 清空输出，防止未初始化垃圾 */

    /* 校准模式：长期存在、可反复使用（KEY3 随时可重进，无次数限制）。
       巡线用 Web 可调的 PID（校准=整定测试跑道，调 Kp 后跑校准即可看效果；
       kd 默认 0 防微分爆炸，已由默认参数保证）。
       校准速度钳制 ≤800Hz：慢速+稳，路口/弯道记录才准。 */
    line_follower_set_pid(g_params.pid_kp, g_params.pid_ki, g_params.pid_kd);

    bool st[SENSOR_COUNT];
    uint32_t base = g_params.calib_speed;
    if (base > 800) base = 800;   /* 校准速度上限（慢速稳跑，路口记录才准；Web 可调） */
    uint32_t lf, rf;

    /* ---- 出停泊区：全黑判断 → 平滑停车 → 圆弧右转汇入 → 归零（与正式版共用） ---- */
    if (!calibration_exit_parking(base)) {
        return false;
    }

    int32_t cross = -1;
    int32_t t_first = -1;
    bool t_found = false;
    bool in_intersection = false;   /* 防抖：进入路口处理一次，离开（全白）后才允许下一次 */
    int lap_phase = 1;              /* 1=采集圈（记录数据），2=验证圈（用标定数据展示效果） */
    uint32_t lost_since = 0;        /* 验证圈丢线计时（ms） */

    line_follower_run(base, &lf, &rf);   /* 初始化 PID 时间基准 */
    motor_start_drive(lf, rf);

    uint32_t t0_ms = (uint32_t)(esp_timer_get_time() / 1000);
    bool done = false;
    uint32_t dbg = 0;

    while (!done) {
        vTaskDelay(pdMS_TO_TICKS(10));

        /* 急停/停止：立即退出校准（电机已被 emergency_stop 停住） */
        if (motor_is_estop_latched()) {
            motor_stop_drive();
            ESP_LOGW(TAG, "calibration aborted by estop");
            return false;
        }

        sensor_get_states(st);
        int32_t pos = motor_get_position(MOTOR_LEFT);
        int16_t err_cur = line_follower_calc_error(st);   /* 日志用 */

        /* 路口检测：状态防抖（不依赖 pos 阈值——传感器全黑/右两路黑就记录，
           避免 pos 行为异常导致漏记）。进入路口处理一次，离开路口才重置。 */
        intersection_type_t it = intersection_judge(st);
        if (it == INT_BOUND_RIGHT) {
            /* 右侧黑：可能是丁字路口（支路在右）被误判成边界——打日志定位实际形态 */
            ESP_LOGI(TAG, "BR @ %d S[%d%d%d%d%d]", (int)pos, st[0], st[1], st[2], st[3], st[4]);
        }
        if (it == INT_CROSS || it == INT_T) {
            if (!in_intersection) {
                in_intersection = true;
                if (it == INT_CROSS && cross < 0) {
                    cross = pos;
                    ESP_LOGI(TAG, "cross @ %d", (int)pos);
                    if (lap_phase == 1) web_server_notify_event("已记录: 十字路口");
                } else if (it == INT_T) {
                    if (!t_found) {
                        if (pos > 500) {          /* 跳过起点附近的 T（停泊区支路口） */
                            t_first = pos;
                            t_found = true;
                            ESP_LOGI(TAG, "T1 @ %d (phase %d)", (int)pos, lap_phase);
                            if (lap_phase == 1) web_server_notify_event("已记录: T字路口");
                        }
                    } else {
                        if (lap_phase == 1) {
                            /* 第 1 圈完成：保存数据（弯道前馈立即生效），进入验证圈 */
                            out->lap_pulses = pos;
                            out->cross_pulses = (cross > 0) ? cross : CROSS_PULSES_DEFAULT;
                            out->t_pulses = t_first;
                            calibration_save(out);
                            ESP_LOGI(TAG, "lap1 done @ %d, verify lap start", (int)pos);
                            web_server_notify_event("数据采集完成, 验证圈开始");
                            lap_phase = 2;
                            cross = -1; t_first = -1; t_found = false;
                            in_intersection = false;
                        } else {
                            /* 第 2 圈完成：验证通过，校准成功 */
                            done = true;
                            ESP_LOGI(TAG, "verify lap done @ %d, calibration success", (int)pos);
                            web_server_notify_event("校准成功 (2圈验证通过)");
                        }
                    }
                }
            }
        } else {
            in_intersection = false;   /* 离开路口区域：允许下一次检测 */
        }

        /* 丢线检测（采集/验证圈都启用）：全白持续 3s = 脱轨 → 提前失败，
           不再傻跑 120s 超时（用户实测：弯道脱轨后一直直行找不到线） */
        if (sensor_all_white()) {
            if (lost_since == 0) lost_since = (uint32_t)(esp_timer_get_time() / 1000);
            if ((uint32_t)(esp_timer_get_time() / 1000) - lost_since > 3000) {
                motor_stop_drive();
                ESP_LOGE(TAG, "line lost (phase %d), calib fail", lap_phase);
                web_server_notify_event("校准失败: 脱轨丢线, 请重校");
                return false;
            }
        } else {
            lost_since = 0;
        }

        /* 巡线控制 */
        line_follower_run(base, &lf, &rf);
        motor_set_drive_freqs(lf, rf);

        /* 串口回传：每 200ms 打印位置/传感器/PID（定位方向与巡线问题） */
        if ((++dbg % 20) == 0) {
            ESP_LOGI(TAG, "pos=%d S[%d%d%d%d%d] err=%d L=%lu R=%lu phase=%d",
                     (int)pos, st[0], st[1], st[2], st[3], st[4], (int)err_cur,
                     (unsigned long)lf, (unsigned long)rf, lap_phase);
        }

        /* 超时保护：采集圈 120s / 验证圈 60s，或累计超过 4×默认圈脉冲 */
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        uint32_t tmax = (lap_phase == 1) ? 120000 : 60000;
        if ((now - t0_ms) > tmax || pos > 4 * LAP_PULSES_DEFAULT) {
            if (lap_phase == 1 && cross > 0 && t_found) {
                out->lap_pulses = pos;
                out->cross_pulses = cross;
                out->t_pulses = t_first;
                done = true;
                ESP_LOGW(TAG, "timeout, use pos=%d as lap", (int)pos);
            } else {
                motor_stop_drive();
                ESP_LOGE(TAG, "calibration fail: cross=%d t=%d phase=%d", (int)cross, t_found, lap_phase);
                web_server_notify_event("校准失败, 请重校");
                return false;
            }
        }
    }

    motor_stop_drive();
    calibration_save(out);   /* 2 圈正常路径第 1 圈已存（幂等），超时兜底路径保证保存 */
    ESP_LOGI(TAG, "calibration done");
    return true;
}
