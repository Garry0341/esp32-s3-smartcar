/**
 * @file state_machine.h
 * @brief 全流程状态机（巡线→取货→放货→循环演示）
 */
#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    STATE_INIT = 0,           /* 上电初始化，舵机归位 */
    STATE_IDLE,               /* 待命，等待启动 */
    STATE_START,              /* 停泊区出发（车头朝外直接前进→右转进环线） */
    STATE_DRIVING,            /* 环线巡线 */
    STATE_APPROACH_CROSS,     /* 接近十字路口，减速 */
    STATE_CROSS_ALIGN,        /* 十字路口停车定位：右转90°进支路→末端停车→转180° */
    STATE_PICKUP,             /* 取货：下降→后退叉货→抬升 */
    STATE_LEAVE_CROSS,        /* 出支路回环线（车头朝外不用掉头） */
    STATE_APPROACH_T,         /* 接近 T 字路口，减速 */
    STATE_T_ALIGN,            /* T 字路口停车定位：右转90°进停泊区→末端停车→转180°车尾朝内 */
    STATE_DROPOFF,            /* 卸货+叉回：下降→前进→抬升→等待→下降→后退→抬升 */
    STATE_LEAVE_T,            /* 出停泊区（车头朝外） */
    STATE_BACK_TO_CROSS,      /* 环线巡线返回取货点 */
    STATE_RETURN_GOODS,       /* 放回货架：进货物区→转180°→下降→前进→抬升 */
    STATE_LEAVE_GOODS,        /* 出货物区 */
    STATE_BACK_TO_HOME,       /* 空载返回停泊区→转180°朝外停车 */
    STATE_LOOP_WAIT,          /* 圈间等待 */
    STATE_CALIBRATING,        /* 校准模式 */
    STATE_ERROR,              /* 异常处理 */
    STATE_STOPPED,            /* 停止/退出循环 */
    STATE_MAX
} state_t;

typedef enum {
    SM_EVENT_START,   /* 启动/继续 */
    SM_EVENT_PAUSE,   /* 暂停 */
    SM_EVENT_STOP,    /* 停止/复位/退出循环 */
    SM_EVENT_CALIB,   /* 校准 */
    SM_EVENT_ESTOP,   /* 紧急停止 */
    SM_EVENT_ERROR,   /* 内部错误 */
    SM_EVENT_MAX
} sm_event_t;

/**
 * @brief 初始化状态机
 */
void state_machine_init(void);

/**
 * @brief 发送事件（按键/Web 调用）
 */
void state_machine_post_event(sm_event_t event);

/**
 * @brief 获取当前状态
 */
state_t state_machine_get_state(void);

/**
 * @brief 获取当前状态字符串（OLED/Web 显示）
 */
const char *state_machine_get_state_str(void);

/**
 * @brief 获取当前圈数
 */
uint32_t state_machine_get_lap(void);

/**
 * @brief 获取动作描述字符串（OLED 第 4 行，如 "巡线"/"取货"）
 */
const char *state_machine_get_action_str(void);

/**
 * @brief 状态机任务入口（FreeRTOS task，内部死循环执行状态流转）
 */
void state_machine_task(void *arg);

/**
 * @brief 校准完成后回调（由校准模块调用，向状态机报告结果）
 */
void state_machine_calib_done(bool success);

/**
 * @brief 单动作调试（Web 调用）：待命状态下执行单个原子动作后回待命
 * @param name  "straight"(param=mm) / "turn90" / "turn180" / "arc_right" /
 *              "servo_down" / "servo_up" / "exit"
 * @param param 动作参数（straight 的位移 mm）
 */
void state_machine_queue_action(const char *name, int32_t param);

#endif /* STATE_MACHINE_H */
