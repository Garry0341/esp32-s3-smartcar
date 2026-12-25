/**
 * @file state_machine.c
 * @brief 全流程状态机：巡线→取货→放货→送回归位→返回→循环（死循环演示）
 *
 * 每圈动作序列（v2，用户确认）：
 *   START(直接前进出停泊区→右转进环线) → DRIVING → 十字路口取货 → 环线
 *   → T 字路口(停泊区)卸货+叉回 → 环线 → 取货点放回货架 → 环线
 *   → 返回停泊区（转180°朝外停车）→ LOOP_WAIT → 下一圈
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "state_machine.h"
#include "motor.h"
#include "sensor.h"
#include "servo.h"
#include "line_follower.h"
#include "intersection.h"
#include "calibration.h"
#include "nvs_config.h"
#include "web_server.h"
#include "config.h"

static const char *TAG = "sm";

static state_t s_state = STATE_INIT;
static uint32_t s_lap = 0;
static QueueHandle_t s_evt_q;
static bool s_goods_carrying = false;   /* 叉臂上是否有货 */
static bool s_calib_mode = false;       /* 校准全流程模式：KEY3 采集成功后低速跑一遍完整流程 */

static int32_t s_branch_in_pulses = 0;      /* 本次进支路直行脉冲（出支路用） */
static int32_t s_pos_at_branch = 0;         /* 进支路巡线段起始位置 */

/* 单动作调试（Web）：待命时排队执行 */
static char s_act_name[16];
static int32_t s_act_param = 0;
static volatile bool s_act_pending = false;

/* mm → 脉冲（PULSES_PER_MM ≈ 15.2） */
static inline int32_t mm_to_pulses(int32_t mm)
{
    return (int32_t)((float)mm * PULSES_PER_MM);
}

/* 模式速度：校准全流程用慢速，执行模式用设定速度 */
static inline uint32_t mode_speed(uint32_t normal_hz)
{
    if (s_calib_mode) {
        uint32_t cs = g_params.calib_speed;
        if (cs > 800) cs = 800;
        return (normal_hz < cs) ? normal_hz : cs;
    }
    return normal_hz;
}

void state_machine_queue_action(const char *name, int32_t param)
{
    if (!name) return;
    snprintf(s_act_name, sizeof(s_act_name), "%s", name);
    s_act_param = param;
    s_act_pending = true;
    ESP_LOGI(TAG, "queue action: %s param=%d", s_act_name, (int)param);
}

static const char *s_state_names[STATE_MAX] = {
    "初始", "待命", "启动", "运行中", "定位", "定位", "取货",
    "转向", "定位", "定位", "卸货", "转向", "返回",
    "归位", "转向", "返回", "等待", "校准",
    "错误", "停止"
};

void state_machine_init(void)
{
    if (!s_evt_q) {
        s_evt_q = xQueueCreate(8, sizeof(sm_event_t));
    }
    s_state = STATE_INIT;
    s_lap = 0;
    s_goods_carrying = false;
    ESP_LOGI(TAG, "state machine init");
}

void state_machine_post_event(sm_event_t event)
{
    if (s_evt_q) {
        xQueueSend(s_evt_q, &event, 0);
    }
}

state_t state_machine_get_state(void) { return s_state; }

const char *state_machine_get_state_str(void) { return s_state_names[s_state]; }

uint32_t state_machine_get_lap(void) { return s_lap; }

const char *state_machine_get_action_str(void)
{
    switch (s_state) {
    case STATE_DRIVING:
    case STATE_BACK_TO_CROSS:
    case STATE_BACK_TO_HOME:   return "巡线";
    case STATE_PICKUP:         return "取货";
    case STATE_DROPOFF:        return "卸货";
    case STATE_RETURN_GOODS:   return "归位";
    case STATE_LOOP_WAIT:      return "等待";
    case STATE_CALIBRATING:    return "校准";
    case STATE_ERROR:          return "错误";
    case STATE_STOPPED:        return "停止";
    case STATE_START:          return "启动";
    case STATE_APPROACH_CROSS:
    case STATE_CROSS_ALIGN:
    case STATE_APPROACH_T:
    case STATE_T_ALIGN:        return "定位";
    case STATE_LEAVE_CROSS:
    case STATE_LEAVE_T:
    case STATE_LEAVE_GOODS:    return "转向";
    default:                   return "待命";
    }
}

/* ---------------- 事件处理 ---------------- */

static void handle_event(sm_event_t ev)
{
    switch (ev) {
    case SM_EVENT_START:
        if (s_state == STATE_IDLE || s_state == STATE_STOPPED || s_state == STATE_ERROR) {
            motor_resume();   /* 清除急停锁存，允许电机运动 */
            s_state = STATE_START;
        }
        break;
    case SM_EVENT_PAUSE:
        if (s_state != STATE_IDLE && s_state != STATE_STOPPED) {
            motor_stop_drive();   /* 普通暂停：立即停但不锁存（急停锁存只归 KEY4/STOP） */
            s_state = STATE_IDLE;
        }
        break;
    case SM_EVENT_STOP:
        /* 普通停止（KEY2）：立即停但不锁存——急停锁存只归 KEY4（SM_EVENT_ESTOP）。
           修复：用户按 KEY2 想退出校准，旧代码走 emergency_stop 置位锁存，
           校准循环误报 "aborted by estop"，且后续动作全被锁死。 */
        motor_stop_drive();
        s_state = STATE_STOPPED;
        break;
    case SM_EVENT_CALIB:
        if (s_state == STATE_IDLE || s_state == STATE_STOPPED || s_state == STATE_ERROR) {
            motor_resume();       /* 急停后按 KEY3 直接解锁重测，无需重启 */
            s_goods_carrying = false;   /* 校准全流程从空车开始 */
            s_calib_mode = false;
            s_state = STATE_CALIBRATING;
        }
        break;
    case SM_EVENT_ESTOP:
        motor_emergency_stop();
        s_state = STATE_STOPPED;
        break;
    default:
        break;
    }
}

/** 非阻塞检查事件（driving 循环内调用，STOP/ESTOP 需即时响应） */
static void poll_events(void)
{
    sm_event_t ev;
    while (xQueueReceive(s_evt_q, &ev, 0) == pdTRUE) {
        handle_event(ev);
    }
}

/* ---------------- 舵机辅助 ---------------- */

static void servo_move_wait(int16_t angle)
{
    servo_set_angle_async(angle);   /* 非阻塞启动平滑移动 */
    while (servo_is_busy()) {       /* 等待期间轮询事件，急停/停止可即时响应 */
        vTaskDelay(pdMS_TO_TICKS(10));
        poll_events();
    }
}

/* ---------------- 巡线行驶（持续模式，直到目标路口/丢线） ---------------- */

typedef enum { TARGET_CROSS, TARGET_T } drive_target_t;

static void drive_until(drive_target_t target)
{
    uint32_t base = s_calib_mode ? g_params.calib_speed : g_params.cruise_speed;
    uint32_t lf, rf;
    line_follower_run(base, &lf, &rf);
    motor_start_drive(lf, rf);

    uint32_t lost_since = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10));
        poll_events();                    /* STOP/ESTOP 可能已切走状态 */
        if (s_state != STATE_DRIVING && s_state != STATE_BACK_TO_CROSS &&
            s_state != STATE_BACK_TO_HOME) {
            return;                       /* 被事件打断 */
        }

        bool states[SENSOR_COUNT];
        sensor_get_states(states);
        int32_t pos = motor_get_position(MOTOR_LEFT);
        int32_t pos_in_lap = (g_calib.lap_pulses > 0) ? (pos % g_calib.lap_pulses) : pos;

        /* 巡线 base：校准模式慢速，执行模式巡航速度 */
        base = s_calib_mode ? g_params.calib_speed : g_params.cruise_speed;

        intersection_type_t it = intersection_check(states, pos_in_lap);
        if (target == TARGET_CROSS && it == INT_CROSS) {
            motor_smooth_stop();   /* 平滑减速滑行停车（非急停），随后直接差动转向 */
            s_state = STATE_APPROACH_CROSS;
            return;
        }
        if (target == TARGET_T && it == INT_T) {
            motor_smooth_stop();
            s_state = STATE_APPROACH_T;
            return;
        }

        /* 巡线丢失 */
        if (sensor_all_white()) {
            if (lost_since == 0) lost_since = (uint32_t)(esp_timer_get_time() / 1000);
            if ((uint32_t)(esp_timer_get_time() / 1000) - lost_since > LINE_LOST_TIMEOUT_MS) {
                motor_stop_drive();
                s_state = STATE_ERROR;
                ESP_LOGE(TAG, "line lost!");
                return;
            }
        } else {
            lost_since = 0;
        }

        line_follower_run(base, &lf, &rf);
        motor_set_drive_freqs(lf, rf);
    }
}

/* ---------------- 支路进出（货物区/停泊区通用） ---------------- */

/**
 * 进支路：差动右转 90°（动作6：圆弧汇入，防万向轮掉边）
 *         → 直行固定距离（取货区进入距离/入站距离，mm）
 *         → 原地转180°（车尾朝末端，动作4）
 */
static void enter_branch(void)
{
    action_arc_right();                     /* 差动右转 90° 进支路 */
    s_pos_at_branch = motor_get_position(MOTOR_LEFT);

    int32_t dist_mm = (s_state == STATE_CROSS_ALIGN)
                        ? g_params.branch_pickup_mm   /* 取货/归位：取货区进入距离 */
                        : g_params.branch_dropoff_mm; /* 卸货/返回：入站距离 */
    motor_move_straight(mm_to_pulses(dist_mm), mode_speed(g_params.park_speed));
    s_branch_in_pulses = motor_get_position(MOTOR_LEFT) - s_pos_at_branch;
    ESP_LOGI(TAG, "branch in: %dmm = %d pulses", (int)dist_mm, (int)s_branch_in_pulses);

    motor_turn(180);   /* 车尾朝支路末端（取货/卸货/停车） */
}

/**
 * 出支路（动作1 变体）：车头朝外 → 直行 → 检测环线全黑 → 平滑停 → 差动右转回环线
 */
static void leave_branch(void)
{
    uint32_t base = mode_speed(g_params.park_speed);
    motor_start_drive(base, base);
    bool black_line = false;
    uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    while (!black_line) {
        vTaskDelay(pdMS_TO_TICKS(10));
        poll_events();
        if (s_state != STATE_LEAVE_CROSS && s_state != STATE_LEAVE_T &&
            s_state != STATE_LEAVE_GOODS) {
            return;   /* 被打断 */
        }
        if (motor_is_estop_latched()) {
            motor_stop_drive();
            return;
        }
        bool st[SENSOR_COUNT];
        sensor_get_states(st);
        black_line = st[0] && st[1] && st[2] && st[3] && st[4];
        if ((uint32_t)(esp_timer_get_time() / 1000) - t0 > 20000) {   /* 20s 超时 */
            motor_stop_drive();
            s_state = STATE_ERROR;
            ESP_LOGE(TAG, "leave branch timeout");
            return;
        }
    }
    motor_smooth_stop();
    action_arc_right();   /* 差动右转回环线 */
}

/* ---------------- 各动作状态 ---------------- */

static void do_start(void)
{
    ESP_LOGI(TAG, "START (lap=%u, calib=%d)", (unsigned)(s_lap + 1), s_calib_mode);
    /* 出停泊区与校准完全一致：全黑判断 → 平滑停车 → 圆弧右转汇入 → 归零 */
    uint32_t spd = s_calib_mode ? g_params.calib_speed : g_params.cruise_speed;
    if (!calibration_exit_parking(spd)) {
        s_state = STATE_ERROR;
        return;
    }
    s_state = STATE_DRIVING;
}

static void do_approach(void)
{
    /* 光电已触发→轮子压路口：走"传感器到后轮轴"距离（mm→脉冲，Web 可调） */
    motor_move_straight(g_params.sensor_axle_comp, mode_speed(g_params.park_speed));
}

static void do_pickup(void)
{
    ESP_LOGI(TAG, "PICKUP");
    servo_move_wait(g_params.servo_pickup);                              /* 下降(7) */
    motor_move_straight(-mm_to_pulses(g_params.pickup_offset_mm),
                        mode_speed(g_params.park_speed));                /* 后退叉货(5负) */
    servo_move_wait(g_params.servo_putdown);                             /* 抬升(8) */
    s_goods_carrying = true;
}

static void do_dropoff(void)
{
    ESP_LOGI(TAG, "DROPOFF");
    servo_move_wait(g_params.servo_pickup);                              /* 下降(7) */
    motor_move_straight(mm_to_pulses(g_params.dropoff_forward_mm),
                        mode_speed(g_params.park_speed));                /* 前进卸货(5) */
    servo_move_wait(g_params.servo_putdown);                             /* 抬升(8) */
    vTaskDelay(pdMS_TO_TICKS(g_params.dropoff_wait_ms));                 /* 等待 */
    servo_move_wait(g_params.servo_pickup);                              /* 下降(7) */
    motor_move_straight(-mm_to_pulses(g_params.pickup_return_mm),
                        mode_speed(g_params.park_speed));                /* 后退叉回(5负) */
    servo_move_wait(g_params.servo_putdown);                             /* 抬升(8) */
    /* carrying 保持 true（货已叉回） */
}

static void do_return_goods(void)
{
    ESP_LOGI(TAG, "RETURN_GOODS");
    servo_move_wait(g_params.servo_pickup);                              /* 下降(7) */
    motor_move_straight(mm_to_pulses(g_params.return_goods_mm),
                        mode_speed(g_params.park_speed));                /* 前进放回货架(5) */
    servo_move_wait(g_params.servo_putdown);                             /* 抬升(8) */
    s_goods_carrying = false;
}

/* ---------------- 单动作调试（Web） ---------------- */

static void run_debug_action(void)
{
    ESP_LOGI(TAG, "run action: %s param=%d", s_act_name, (int)s_act_param);
    if      (!strcmp(s_act_name, "straight"))   { motor_move_straight(mm_to_pulses(s_act_param), g_params.park_speed); }
    else if (!strcmp(s_act_name, "turn90"))     { motor_turn(90); }
    else if (!strcmp(s_act_name, "turn180"))    { motor_turn(180); }
    else if (!strcmp(s_act_name, "arc_right"))  { action_arc_right(); }
    else if (!strcmp(s_act_name, "servo_down")) { servo_move_wait(g_params.servo_pickup); }
    else if (!strcmp(s_act_name, "servo_up"))   { servo_move_wait(g_params.servo_putdown); }
    else if (!strcmp(s_act_name, "exit"))       { calibration_exit_parking(g_params.cruise_speed); }
    else { ESP_LOGW(TAG, "unknown action: %s", s_act_name); }
    web_server_notify_event("动作执行完成");
}

/* ---------------- 任务主循环 ---------------- */

void state_machine_task(void *arg)
{
    ESP_LOGI(TAG, "task start");

    for (;;) {
        poll_events();   /* 先处理挂起事件 */

        switch (s_state) {
        case STATE_INIT:
            s_state = STATE_IDLE;
            break;

        case STATE_IDLE:
        case STATE_STOPPED:
            /* 单动作调试（Web）：待命/停止态都能执行——执行前自动解除急停锁存，
               急停停车后点调试按钮即可恢复动作（车停→解锁→继续调试） */
            if (s_act_pending) {
                s_act_pending = false;
                motor_resume();
                run_debug_action();
                break;
            }
            /* 等待事件（OLED 显示由显示任务负责） */
            vTaskDelay(pdMS_TO_TICKS(50));
            break;

        case STATE_START:
            do_start();
            break;

        case STATE_DRIVING:
            drive_until(TARGET_CROSS);
            break;

        case STATE_APPROACH_CROSS:
            do_approach();
            s_state = STATE_CROSS_ALIGN;
            break;

        case STATE_CROSS_ALIGN:
            enter_branch();
            if (s_state == STATE_CROSS_ALIGN) {   /* 未出错 */
                s_state = s_goods_carrying ? STATE_RETURN_GOODS : STATE_PICKUP;
            }
            break;

        case STATE_PICKUP:
            do_pickup();
            s_state = STATE_LEAVE_CROSS;
            break;

        case STATE_LEAVE_CROSS:
            leave_branch();
            s_state = STATE_DRIVING;
            break;

        case STATE_APPROACH_T:
            do_approach();
            s_state = STATE_T_ALIGN;
            break;

        case STATE_T_ALIGN:
            enter_branch();
            if (s_state == STATE_T_ALIGN) {
                s_state = s_goods_carrying ? STATE_DROPOFF : STATE_LOOP_WAIT;
            }
            break;

        case STATE_DROPOFF:
            do_dropoff();
            s_state = STATE_LEAVE_T;
            break;

        case STATE_LEAVE_T:
            leave_branch();
            s_state = STATE_BACK_TO_CROSS;
            break;

        case STATE_BACK_TO_CROSS:
            drive_until(TARGET_CROSS);
            break;

        case STATE_RETURN_GOODS:
            do_return_goods();
            s_state = STATE_LEAVE_GOODS;
            break;

        case STATE_LEAVE_GOODS:
            leave_branch();
            s_state = STATE_BACK_TO_HOME;
            break;

        case STATE_BACK_TO_HOME:
            drive_until(TARGET_T);
            break;

        case STATE_LOOP_WAIT:
            if (s_calib_mode) {
                /* 校准全流程演练结束：不循环、不记圈数，回待命 */
                s_calib_mode = false;
                ESP_LOGI(TAG, "calib full demo done, back to IDLE");
                web_server_notify_event("校准全流程完成");
                s_state = STATE_IDLE;
            } else {
                s_lap++;
                ESP_LOGI(TAG, "lap %u done, wait %ums", (unsigned)s_lap, (unsigned)g_params.loop_wait_ms);
                vTaskDelay(pdMS_TO_TICKS(g_params.loop_wait_ms));
                s_state = STATE_START;
            }
            break;

        case STATE_CALIBRATING: {
            calib_data_t c;
            bool ok = calibration_run(&c);
            if (ok) {
                ESP_LOGI(TAG, "calibration ok, back to IDLE");
                web_server_notify_event("校准完成, 数据已保存");
            } else {
                ESP_LOGE(TAG, "calibration failed");
                web_server_notify_event("校准失败");
            }
            s_calib_mode = false;   /* 校准=纯采集，动作链只归 KEY1 */
            s_state = STATE_IDLE;
            break;
        }

        case STATE_ERROR:
            motor_stop_drive();
            ESP_LOGE(TAG, "ERROR state, press KEY2 to reset");
            s_state = STATE_STOPPED;   /* 需要 STOP/RESET 后重新 START */
            break;

        default:
            s_state = STATE_IDLE;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void state_machine_calib_done(bool success)
{
    /* 校准由状态机自身阻塞执行，此回调保留给其他调用方 */
    (void)success;
}
