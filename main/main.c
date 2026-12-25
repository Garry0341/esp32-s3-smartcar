/**
 * @file main.c
 * @brief 主入口：初始化所有驱动/参数/服务，启动状态机与显示任务
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "motor.h"
#include "sensor.h"
#include "servo.h"
#include "oled.h"
#include "key.h"
#include "adc.h"
#include "line_follower.h"
#include "calibration.h"
#include "nvs_config.h"
#include "state_machine.h"
#include "web_server.h"
#include "config.h"

static const char *TAG = "main";

/* 全局运行时参数（nvs_config.h 声明 extern） */
runtime_params_t g_params;

/* 上电浪涌防护：复位瞬间 GPIO3 为高阻，若驱动器 EN 无内部上拉会被视为
   "使能"→ 电机瞬间通电（浪涌电流）→ 电源跌落 → 芯片欠压复位 → 无限重启。
   用构造器在 app_main 之前（启动最早阶段）就把 EN 配成输出高电平（禁用），
   使能窗口压到最短。注意：构造函数执行前的极短窗口仍依赖硬件——
   根治方法：GPIO3 与 3.3V 之间焊一个 10K 上拉电阻（复位期间即禁用）。 */
__attribute__((constructor))
static void early_disable_motor_en(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_EN_MOTORS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(PIN_EN_MOTORS, 1);   /* 高电平 = 禁用 */
}

/* ---------------- 按键事件 → 状态机 ---------------- */

static void key_cb(key_id_t key, bool long_press)
{
    (void)long_press;
    switch (key) {
    case KEY_START: {
        state_t st = state_machine_get_state();
        if (st == STATE_IDLE || st == STATE_STOPPED) {
            state_machine_post_event(SM_EVENT_START);
        } else {
            state_machine_post_event(SM_EVENT_PAUSE);
        }
        break;
    }
    case KEY_STOP:
        /* 普通停止：立即停车但不锁存（急停锁存只归 KEY4）。
           修复：旧代码直接 motor_emergency_stop() 置位锁存，绕过状态机的
           SM_EVENT_STOP（已改不锁存）——按 KEY2 会误报"estop"且锁死后续动作。 */
        motor_stop_drive();
        state_machine_post_event(SM_EVENT_STOP);
        break;
    case KEY_CALIB:
        state_machine_post_event(SM_EVENT_CALIB);
        break;
    case KEY_ESTOP:
        /* 紧急停止：立即刹车 */
        motor_emergency_stop();
        state_machine_post_event(SM_EVENT_ESTOP);
        break;
    default:
        break;
    }
}

/* ---------------- 显示任务（OLED + Web 状态快照） ---------------- */

static void display_task(void *arg)
{
    (void)arg;
    uint32_t tick = 0;
    for (;;) {
        bool sensors[5];
        sensor_get_states(sensors);
        uint8_t batt = adc_battery_level();
        uint8_t keys = key_pressed_mask();

        int32_t pos = motor_get_position(MOTOR_LEFT);
        uint32_t speed = g_params.cruise_speed;
        state_t st = state_machine_get_state();
        if (st == STATE_IDLE || st == STATE_STOPPED) speed = 0;

        oled_show_main(state_machine_get_state_str(), speed, pos,
                       state_machine_get_lap(), state_machine_get_action_str(),
                       batt, keys);
        oled_refresh();

        /* 每 2 拍（约 400ms）更新 Web 状态快照 */
        if (++tick % 2 == 0) {
            web_server_update_status(state_machine_get_state_str(),
                                     state_machine_get_action_str(),
                                     speed, pos, state_machine_get_lap(),
                                     batt, sensors);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ---------------- 主入口 ---------------- */

void app_main(void)
{
#if TEST_MODE == 1
    /* ============ 轮子 90° 角度核对测试 ============
       按 16 细分（MOTOR_STEPS_PER_REV=3200 脉冲/圈）：800 脉冲 = 90°。
       上电自动循环：左轮转 800 脉冲 → 停 3s → 右轮转 800 脉冲 → 停 3s。 */
    nvs_config_init();
    nvs_config_load(&g_params);
    motor_init();
    ESP_LOGW(TAG, "WHEEL TEST: 800 pulses per wheel, expect 90 deg at 16 microstep");
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        ESP_LOGI(TAG, "LEFT wheel turn 800 pulses...");
        motor_move_pulses(MOTOR_LEFT, 800, 400);
        vTaskDelay(pdMS_TO_TICKS(3000));
        ESP_LOGI(TAG, "RIGHT wheel turn 800 pulses...");
        motor_move_pulses(MOTOR_RIGHT, 800, 400);
    }
#elif TEST_MODE == 2
    /* ============ 巡线测试（三段式，可控） ============
       phase1(20s)：电机不转，OLED 显示 S:xxxxx 传感器位图（1=黑）——先确认
                     OLED 正常、传感器极性正确（手挡 CH1~CH5 对应位变 1）。
       phase2：按 KEY1 才启动巡线（等你就位）。
       phase3：低速巡线，禁用微分(kd=0)+修正限幅±400（防自转）；KEY4 停止。
       OLED：S=传感器位图 ERR=偏差 C=修正量 L/R=轮速。 */
    nvs_config_init();
    nvs_config_load(&g_params);
    line_follower_set_pid(g_params.pid_kp, g_params.pid_ki, 0);   /* 测试禁用微分 */
    motor_init();
    sensor_init();
    oled_init();
    key_init(NULL);
    ESP_LOGW(TAG, "LINE TEST phase1: 20s sensor check, motors idle");

    /* phase1：20 秒静止读传感器 */
    for (int i = 0; i < 20; i++) {
        bool st[5];
        sensor_get_states(st);
        char buf[32];
        oled_show_text_line(0, "SENSOR CHECK 20s");
        snprintf(buf, sizeof(buf), "S:%d%d%d%d%d", st[0], st[1], st[2], st[3], st[4]);
        oled_show_text_line(1, buf);
        oled_show_text_line(2, "1=black hit");
        snprintf(buf, sizeof(buf), "start in %ds", 20 - i);
        oled_show_text_line(3, buf);
        oled_refresh();
        key_update();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    /* phase2：10 秒准备（可提前按 KEY1 立即启动；不按则倒计时结束自动启动） */
    ESP_LOGW(TAG, "LINE TEST phase2: press KEY1 to start now, or auto in 10s");
    for (int i = 0; i < 10; i++) {
        key_update();
        if (key_is_pressed(KEY_START)) break;
        bool st[5];
        sensor_get_states(st);
        char buf[32];
        oled_show_text_line(0, "READY - follow");
        snprintf(buf, sizeof(buf), "S:%d%d%d%d%d", st[0], st[1], st[2], st[3], st[4]);
        oled_show_text_line(1, buf);
        oled_show_text_line(2, "KEY1 now / auto");
        snprintf(buf, sizeof(buf), "start in %ds", 10 - i);
        oled_show_text_line(3, buf);
        oled_refresh();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    while (key_is_pressed(KEY_START)) { key_update(); vTaskDelay(20); }

    /* phase3：先"探针"验证电机路径（左轮应微动 200 脉冲），再持续巡线；KEY4 停止 */
    ESP_LOGW(TAG, "LINE TEST phase3: probe L200, then following");
    motor_move_pulses(MOTOR_LEFT, 200, 400);   /* 探针：能看到左轮转一下=电机路径通 */
    vTaskDelay(pdMS_TO_TICKS(300));
    motor_start_drive(800, 800);
    uint32_t tick = 0;
    for (;;) {
        key_update();
        if (key_is_pressed(KEY_ESTOP)) {
            motor_stop_drive();
            oled_show_text_line(0, "STOPPED");
            oled_show_text_line(1, "reflash to re-run");
            oled_refresh();
            ESP_LOGW(TAG, "line test stopped by KEY4");
            for (;;) { key_update(); vTaskDelay(100); }
        }
        if ((tick % 5) == 0) {   /* 每 50ms 巡线计算 */
            bool st[5];
            sensor_get_states(st);
            int16_t err = line_follower_calc_error(st);
            int16_t corr = line_follower_pid(err, 50);   /* dt 单位毫秒！ */
            if (corr > 400)  corr = 400;
            if (corr < -400) corr = -400;
            uint32_t l = (uint32_t)(800 + corr);
            uint32_t r = (uint32_t)(800 - corr);
            if (l < MOTOR_MIN_SPEED) l = MOTOR_MIN_SPEED;
            if (r < MOTOR_MIN_SPEED) r = MOTOR_MIN_SPEED;
            if (l > MOTOR_MAX_SPEED) l = MOTOR_MAX_SPEED;
            if (r > MOTOR_MAX_SPEED) r = MOTOR_MAX_SPEED;
            motor_set_drive_freqs(l, r);

            if ((tick % 20) == 0) {   /* 每 200ms 刷 OLED */
                char buf[32];
                oled_show_text_line(0, "LINE FOLLOW RUN");
                snprintf(buf, sizeof(buf), "S:%d%d%d%d%d", st[0], st[1], st[2], st[3], st[4]);
                oled_show_text_line(1, buf);
                snprintf(buf, sizeof(buf), "ERR:%d C:%d", (int)err, (int)corr);
                oled_show_text_line(2, buf);
                snprintf(buf, sizeof(buf), "L:%lu R:%lu", (unsigned long)l, (unsigned long)r);
                oled_show_text_line(3, buf);
                oled_refresh();
            }
            ESP_LOGI(TAG, "S[%d%d%d%d%d] err=%d corr=%d L=%lu R=%lu",
                     st[0], st[1], st[2], st[3], st[4], (int)err, (int)corr,
                     (unsigned long)l, (unsigned long)r);
        }
        tick++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
#else
    ESP_LOGI(TAG, "SmartCarcode starting...");
    /* 重要提示：首次上电必须先 KEY3 校准一次，否则路口检测用默认脉冲位置会漏检 */
    ESP_LOGW(TAG, "REMINDER: run calibration first (KEY3) before starting loop");

    /* 存储与参数（nvs_config_init 内部已做 nvs_flash_init，避免重复初始化） */
    nvs_config_init();
    nvs_config_load(&g_params);
    calibration_load(&g_calib);
    line_follower_set_pid(g_params.pid_kp, g_params.pid_ki, g_params.pid_kd);

    /* 驱动初始化 */
    motor_init();
    sensor_init();
    servo_init();
    oled_init();
    adc_init();
    key_init(key_cb);
    state_machine_init();

    oled_clear();
    oled_show_text_line(0, "SmartCarcode v1.0");
    oled_show_text_line(1, "WiFi: smartcar");
    oled_refresh();

    /* 舵机归位（抬起） */
    servo_set_angle(g_params.servo_putdown);

    /* Web 服务（WiFi AP） */
    web_server_start();
    web_server_log("system ready");

    /* 任务 */
    xTaskCreate(state_machine_task, "state_machine", 8192, NULL, 5, NULL);
    xTaskCreate(display_task, "display", 4096, NULL, 3, NULL);

    ESP_LOGI(TAG, "ready: state=IDLE, press KEY1 or Web start");
#endif /* TEST_MODE */
}
