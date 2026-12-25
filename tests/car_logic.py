# -*- coding: utf-8 -*-
"""
car_logic.py — SmartCarcode 核心算法的 PC 端（host）纯逻辑复刻

用于在 PC 上对 ESP32-S3 固件中的核心算法做逻辑验证（不编译/不烧录）。
每个函数在注释中标明其对应的 C 模块与头文件。

对应关系：
    calc_error        -> main/line_follower.c line_follower_calc_error()  (line_follower.h)
    pid_step          -> main/line_follower.c line_follower_pid()         (line_follower.h / config.h PID_*_DEFAULT)
    judge_intersection-> main/intersection.c intersection_judge()         (intersection.h)
    CarStateMachine   -> main/state_machine.c state_machine_task()        (state_machine.h / README 第七节)

以 C 头文件 / README 为准；如无冲突，本文件即为最终定义。
"""
from __future__ import annotations

# ============================================================================
# 1. 巡线偏差：加权重心法
#    复刻 main/line_follower.c 的 line_follower_calc_error()
#    权重定义（与 line_follower.h 注释一致）：CH1=-2, CH2=-1, CH3=0, CH4=+1, CH5=+2
#    true=黑线（光电检测到黑线）
# ============================================================================
SENSOR_WEIGHTS = (-2, -1, 0, +1, +2)  # CH1..CH5


def calc_error(states):
    """计算 5 路光电加权重心偏差。

    :param states: 长度为 5 的可迭代对象，元素为 bool（True=黑线），顺序 CH1..CH5
    :return: int，范围 -100~+100；>0 偏右，<0 偏左；无黑线返回 0。
    """
    states = [bool(s) for s in states]
    assert len(states) == 5, "states 必须为 5 路"
    active = [i for i, on in enumerate(states) if on]
    n = len(active)
    if n == 0:
        return 0
    # 加权重心：error = sum(weight) / n * 50（对应 C 中先求和再除以黑线数）
    total = sum(SENSOR_WEIGHTS[i] for i in active)
    return int(round(total / n * 50.0))


# ============================================================================
# 2. 位置式 PID
#    复刻 main/line_follower.c 的 line_follower_pid()
#    默认参数来自 config.h：PID_KP_DEFAULT=1.5, PID_KI_DEFAULT=0.0, PID_KD_DEFAULT=0.3
#    out = kp*err + ki*积分 + kd*(err-prev_err)/dt
#    （Ki 默认为 0，积分项默认关闭，仅保留结构；dt 归一化为秒）
# ============================================================================
PID_KP_DEFAULT = 1.5
PID_KI_DEFAULT = 0.0
PID_KD_DEFAULT = 0.3


def pid_step(err, prev_err, kp=PID_KP_DEFAULT, ki=PID_KI_DEFAULT,
             kd=PID_KD_DEFAULT, dt=1.0):
    """位置式 PID 一步计算，返回输出修正量（浮点，C 端取整为 int16_t）。

    :param err: 当前偏差（-100~+100）
    :param prev_err: 上一次偏差
    :param kp, ki, kd: PID 参数（默认取 config.h PID_*_DEFAULT）
    :param dt: 距上次调用的时间，归一化到秒（dt=1.0 表示一个控制周期）
    """
    # 积分项：默认为 0（ki=0），此处保留累加结构，便于后续开启
    integral = err  # 位置式简化：本步积分贡献（真实实现中会累加，ki=0 时不影响结果）
    out = kp * err + ki * integral + kd * (err - prev_err) / dt
    return out


# ============================================================================
# 3. 路口判定表
#    复刻 main/intersection.c 的 intersection_judge()（intersection.h 判定表）
#    判定顺序很重要（先判全黑十字，再判 T，再判左右边界）：
#      1) 5 路全黑            -> CROSS（十字路口=取货点）
#      2) CH4&CH5 黑 且 CH1~3 全白 -> T（T 字路口=放货点/停泊区）
#      3) CH4&CH5 黑          -> BOUND_RIGHT（右边界，左转修正）
#      4) CH1&CH2 黑          -> BOUND_LEFT（左边界，右转修正）
#      5) 其它                -> NONE
# ============================================================================


def judge_intersection(states):
    """根据 5 路光电状态判定路口类型（单次判定，无脉冲确认）。

    :param states: 长度为 5，True=黑线，顺序 CH1..CH5
    :return: str，取值为 CROSS / T / BOUND_RIGHT / BOUND_LEFT / NONE
    """
    states = [bool(s) for s in states]
    assert len(states) == 5, "states 必须为 5 路"
    ch1, ch2, ch3, ch4, ch5 = states

    if ch1 and ch2 and ch3 and ch4 and ch5:
        return "CROSS"
    if ch4 and ch5 and not (ch1 or ch2 or ch3):
        return "T"
    if ch4 and ch5:
        return "BOUND_RIGHT"
    if ch1 and ch2:
        return "BOUND_LEFT"
    return "NONE"


# ============================================================================
# 4. 全流程状态机（循环演示 v2）
#    复刻 main/state_machine.c 的状态流转逻辑（state_machine.h / README 第七节）
#
#    每圈 v2 序列（与 README"循环演示·每圈动作序列"对应）：
#       START       -> 1. 停泊区出发：车头朝外，直接前进→右转进环线
#       DRIVING     ->    环线巡线
#       PICKUP      -> 2. 十字路口(取货)：停车→右转90°进支路→巡线到末端→转180°→下降→后退叉货→抬升
#       DRIVING     -> 3. 回环线：直接出支路→右转90°回环线
#       DROPOFF     -> 4. T字路口(放货)：停车→右转90°进停泊区→末端停车→转180°→下降→前进卸货→抬升→等待→下降→后退叉回→抬升
#       DRIVING     ->    环线巡线
#       RETURN_GOODS-> 5. 送回归位：出停泊区→环线→进货物区→停车→转180°→下降→前进放回→抬升
#       DRIVING     ->    环线巡线
#       BACK_TO_HOME-> 6. 返回：出货物区→环线→回停泊区→转180°朝外停车（舵机无动作）
#       LOOP_WAIT   -> 7. 等待 2s → 下一圈（死循环；KEY2 退出）
# ============================================================================
# 每圈状态序列（状态名，对应 README 步骤号）
LAP_SEQUENCE = [
    ("START", 1),
    ("DRIVING", None),          # 环线巡线（连接段）
    ("PICKUP", 2),
    ("DRIVING", None),          # 出支路回环线（第3步）
    ("DROPOFF", 4),
    ("DRIVING", None),          # 环线巡线（连接段）
    ("RETURN_GOODS", 5),
    ("DRIVING", None),          # 环线巡线（连接段）
    ("BACK_TO_HOME", 6),
    ("LOOP_WAIT", 7),
]


class CarStateMachine:
    """循环演示 v2 状态机（host 复刻）。

    step() 每次调用推进一个状态（模拟该状态"执行完成"）；
    lap 记录已完成的圈数（完成 LOOP_WAIT 并回到下一圈 START 时 +1）。
    """

    def __init__(self):
        self._seq = LAP_SEQUENCE
        self._idx = 0
        self.state = self._seq[0][0]  # 初始 START
        self.lap = 0

    @property
    def step_no(self):
        """当前状态对应的 README 步骤号（连接段 DRIVING 返回 None）。"""
        return self._seq[self._idx][1]

    def step(self):
        """推进到下一个状态（模拟当前状态执行完成）。

        :return: 新状态名（str）
        """
        prev = self._seq[self._idx][0]
        self._idx = (self._idx + 1) % len(self._seq)
        new = self._seq[self._idx][0]
        self.state = new
        # 完成一整圈：LOOP_WAIT 结束后回到 START，lap 递增
        if prev == "LOOP_WAIT" and new == "START":
            self.lap += 1
        return new

    def sequence_this_lap(self):
        """返回当前这一圈从 START 到 LOOP_WAIT 的状态名列表（不含下一圈 START）。"""
        names = [s for s, _ in self._seq]
        return list(names)

    def run_laps(self, n):
        """跑 n 圈，返回每圈的状态序列（list of list，含各圈 START..LOOP_WAIT）。"""
        laps = []
        for _ in range(n):
            seq = [self.state]
            while self.state != "LOOP_WAIT":
                seq.append(self.step())
            laps.append(seq)
            self.step()  # LOOP_WAIT -> 下一圈 START
        return laps
