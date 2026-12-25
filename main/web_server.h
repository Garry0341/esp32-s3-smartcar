/**
 * @file web_server.h
 * @brief WiFi AP + HTTP 服务器（状态/控制/调参/日志）
 *
 * 接口：
 *   GET  /status   状态 JSON（轮询 500ms）
 *   POST /cmd      控制命令（start/stop/reset/calib/estop/pause）
 *   POST /param    参数调节（JSON）
 *   POST /save     保存参数到 NVS
 *   GET  /log      日志（最近 N 条）
 *   GET  /          内置 Web UI 页面
 */
#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <stdint.h>
#include <stdbool.h>

#include "nvs_config.h"

/**
 * @brief 启动 WiFi AP + HTTP 服务器
 */
void web_server_start(void);

/**
 * @brief 停止 HTTP 服务器（可选）
 */
void web_server_stop(void);

/**
 * @brief 供状态机/驱动调用：上报状态（Web /status 返回）
 */
void web_server_update_status(const char *state_str, const char *action_str,
                              uint32_t speed_hz, int32_t pos_pulses,
                              uint32_t lap, uint8_t batt_level,
                              const bool sensor_states[5]);

/**
 * @brief 追加一条日志（Web /log 返回，环形缓冲）
 */
void web_server_log(const char *fmt, ...);

/**
 * @brief 上报一条用户可见事件（校准记录路口/弯道/完成等），Web 页面弹窗提示
 */
void web_server_notify_event(const char *msg);

/**
 * @brief 获取当前运行时参数指针（Web /param 读写用）
 */
runtime_params_t *web_server_get_params(void);

#endif /* WEB_SERVER_H */
