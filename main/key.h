/**
 * @file key.h
 * @brief 4 按键处理（高电平触发，软件消抖，按下状态实时可查）
 */
#ifndef KEY_H
#define KEY_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    KEY_START = 0,   /* KEY1 启动/暂停 */
    KEY_STOP,        /* KEY2 停止/复位/退出循环 */
    KEY_CALIB,       /* KEY3 校准模式 */
    KEY_ESTOP,       /* KEY4 紧急停止 */
    KEY_MAX
} key_id_t;

typedef void (*key_callback_t)(key_id_t key, bool long_press);

/**
 * @brief 初始化按键 GPIO（输入下拉，高电平触发）
 * @param cb 按键事件回调（按下抬起/长按），可传 NULL
 */
void key_init(key_callback_t cb);

/**
 * @brief 周期调用（如每 10ms），处理消抖与事件
 */
void key_update(void);

/**
 * @brief 查询某键当前是否按下（供 OLED 波浪号显示）
 */
bool key_is_pressed(key_id_t key);

/**
 * @brief 查询按键状态位图（bit0=KEY1...bit3=KEY4）
 */
uint8_t key_pressed_mask(void);

#endif /* KEY_H */
