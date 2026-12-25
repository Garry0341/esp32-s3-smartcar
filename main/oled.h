/**
 * @file oled.h
 * @brief SH1106 OLED 显示（I2C 128x64，四行布局+电量+按键波浪号）
 */
#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 初始化 OLED（I2C GPIO14/15，地址 0x3C）
 */
void oled_init(void);

/**
 * @brief 全屏清屏
 */
void oled_clear(void);

/**
 * @brief 显示四行主界面
 * @param state_str  状态（如 "运行中"/"待命"）
 * @param speed_hz   当前速度
 * @param pos_pulses 位置脉冲
 * @param lap        圈数
 * @param action_str 动作（如 "巡线"/"取货"）
 * @param batt_level 电量格（0~5）
 * @param key_pressed 4 个按键按下状态（bit0=KEY1...bit3=KEY4），按下显示波浪号
 */
void oled_show_main(const char *state_str, uint32_t speed_hz, int32_t pos_pulses,
                    uint32_t lap, const char *action_str,
                    uint8_t batt_level, uint8_t key_pressed);

/**
 * @brief 显示单行文本（调试/错误提示用）
 * @param line 0~7
 */
void oled_show_text_line(uint8_t line, const char *text);

/**
 * @brief 刷新缓冲到屏幕（调用上面的 show 函数后需调用）
 */
void oled_refresh(void);

#endif /* OLED_H */
