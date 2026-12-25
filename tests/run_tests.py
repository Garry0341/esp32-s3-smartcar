# -*- coding: utf-8 -*-
"""
run_tests.py — SmartCarcode 核心算法 host 模拟测试

覆盖 car_logic.py 四个模块：偏差计算 / PID / 路口判定 / 状态机 v2 循环。
纯 Python 无第三方依赖，输出逐项 PASS/FAIL，写 report.txt，有 FAIL 时退出码非 0。

用法：
    python run_tests.py
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from car_logic import (
    calc_error,
    pid_step,
    judge_intersection,
    CarStateMachine,
    PID_KP_DEFAULT,
    PID_KI_DEFAULT,
    PID_KD_DEFAULT,
)

# ---------------------------------------------------------------------------
# 结果收集
# ---------------------------------------------------------------------------
PASSED = 0
FAILED = 0
RESULTS = []  # (模块, 用例名, True/False, 说明)


def check(module, name, cond, detail=""):
    """记录一条用例结果并打印。"""
    global PASSED, FAILED
    if cond:
        PASSED += 1
        line = f"PASS  [{module}] {name}"
    else:
        FAILED += 1
        line = f"FAIL  [{module}] {name}  {detail}"
    print(line)
    RESULTS.append((module, name, cond, detail))


def approx(a, b, eps=1e-9):
    return abs(a - b) <= eps


# ---------------------------------------------------------------------------
# 1. 偏差计算 calc_error（对应 line_follower_calc_error）
# ---------------------------------------------------------------------------
def test_calc_error():
    m = "calc_error"
    cases = [
        # (states, 期望)  顺序 CH1..CH5, True=黑线
        ([False, False, True, False, False], 0),    # CH3 单独黑 = 0
        ([False, False, False, True, False], +50),  # CH4 黑 = +50
        ([False, False, False, False, True], +100), # CH5 黑 = +100
        ([False, True, False, False, False], -50),  # CH2 黑 = -50
        ([True, False, False, False, False], -100), # CH1 黑 = -100
        ([True, True, True, True, True], 0),        # 全黑 = 0
        ([False, True, False, True, False], 0),     # CH2+CH4 黑 = 0
        ([False, False, False, False, False], 0),   # 无黑 = 0
    ]
    for states, expected in cases:
        got = calc_error(states)
        check(m, f"states={states}", got == expected,
              f"期望 {expected} 实得 {got}")


# ---------------------------------------------------------------------------
# 2. PID pid_step（对应 line_follower_pid / config.h PID_*_DEFAULT）
# ---------------------------------------------------------------------------
def test_pid():
    m = "pid"
    # 默认参数应与 config.h 一致
    check(m, "默认参数来自 config.h",
          approx(PID_KP_DEFAULT, 1.5) and approx(PID_KI_DEFAULT, 0.0)
          and approx(PID_KD_DEFAULT, 0.3),
          f"kp={PID_KP_DEFAULT} ki={PID_KI_DEFAULT} kd={PID_KD_DEFAULT}")

    # 恒定误差 e：无积分（ki=0），稳态输出 = kp*e（微分项为 0）
    e = 10.0
    out = pid_step(e, e)  # err == prev_err -> 微分项 0
    check(m, f"恒定误差 e={e} 稳态输出=kp*e",
          approx(out, PID_KP_DEFAULT * e),
          f"期望 {PID_KP_DEFAULT * e} 实得 {out}")

    # 误差阶跃：prev_err=0 -> e，微分项首次响应 = kd*(e-0)/1s
    e = 10.0
    out = pid_step(e, 0.0, kp=PID_KP_DEFAULT, ki=PID_KI_DEFAULT,
                   kd=PID_KD_DEFAULT, dt=1.0)
    deriv = PID_KD_DEFAULT * (e - 0.0) / 1.0
    check(m, f"阶跃 e=0->{e} 微分项=kd*e",
          approx(out - PID_KP_DEFAULT * e, deriv),
          f"微分贡献期望 {deriv} 实得 {out - PID_KP_DEFAULT * e}")

    # 微分项与 dt 成反比（dt=0.5s 时微分响应翻倍）
    out_half = pid_step(e, 0.0, kd=PID_KD_DEFAULT, dt=0.5)
    deriv_half = PID_KD_DEFAULT * (e - 0.0) / 0.5
    check(m, "dt=0.5s 微分响应翻倍",
          approx(out_half - PID_KP_DEFAULT * e, deriv_half),
          f"期望 {deriv_half} 实得 {out_half - PID_KP_DEFAULT * e}")

    # ki 打开时积分贡献（保留结构验证）
    out_ki = pid_step(e, 0.0, kp=1.0, ki=2.0, kd=0.0, dt=1.0)
    check(m, "ki=2.0 积分项贡献=ki*err",
          approx(out_ki, 1.0 * e + 2.0 * e),
          f"期望 {1.0 * e + 2.0 * e} 实得 {out_ki}")


# ---------------------------------------------------------------------------
# 3. 路口判定 judge_intersection（对应 intersection_judge 判定表）
# ---------------------------------------------------------------------------
def test_intersection():
    m = "intersection"
    cases = [
        # (states, 期望)
        ([True, True, True, True, True], "CROSS"),          # 全黑 -> CROSS
        ([False, False, False, True, True], "T"),           # CH4+5 黑 且 CH1-3 全白 -> T
        ([False, False, True, True, True], "BOUND_RIGHT"),  # CH4+5 黑 但 CH3 也黑 -> 不是 T
        ([True, True, False, False, False], "BOUND_LEFT"),  # CH1+2 黑 -> BOUND_LEFT
        ([False, False, False, False, False], "NONE"),      # 全白 -> NONE
        ([False, True, True, True, True], "BOUND_RIGHT"),   # CH4+5 黑 -> BOUND_RIGHT
    ]
    for states, expected in cases:
        got = judge_intersection(states)
        check(m, f"states={states}", got == expected,
              f"期望 {expected} 实得 {got}")

    # 判定顺序验证：全黑优先于其它组合
    check(m, "判定顺序: 全黑优先于 BOUND 分支",
          judge_intersection([True, True, True, True, True]) == "CROSS",
          f"实得 {judge_intersection([True, True, True, True, True])}")


# ---------------------------------------------------------------------------
# 4. 状态机 CarStateMachine（对应 state_machine v2 循环）
# ---------------------------------------------------------------------------
def test_state_machine():
    m = "state_machine"
    sm = CarStateMachine()

    # 期望每圈序列（README v2 顺序）
    expected_round = [
        "START", "DRIVING", "PICKUP", "DRIVING", "DROPOFF",
        "DRIVING", "RETURN_GOODS", "DRIVING", "BACK_TO_HOME", "LOOP_WAIT",
    ]
    check(m, "每圈序列定义正确",
          sm.sequence_this_lap() == expected_round,
          f"实得 {sm.sequence_this_lap()}")

    # 跑 3 圈
    laps = sm.run_laps(3)

    # 每圈包含关键状态，且顺序符合
    ok_seq = all(
        lap == expected_round
        and "PICKUP" in lap and "DROPOFF" in lap
        and "RETURN_GOODS" in lap and "BACK_TO_HOME" in lap
        and "LOOP_WAIT" in lap
        for lap in laps
    )
    check(m, "跑 3 圈每圈序列含 PICKUP→DROPOFF→RETURN_GOODS→BACK_TO_HOME→LOOP_WAIT",
          ok_seq,
          f"圈序列={laps}")

    # lap 从 1 递增到 3
    check(m, "lap 从 1 递增到 3", sm.lap == 3, f"实得 lap={sm.lap}")

    # LOOP_WAIT 之后回到 START（死循环），且下一圈仍可继续
    check(m, "LOOP_WAIT 后回到 START",
          sm.state == "START", f"实得 state={sm.state}")
    nxt = sm.step()
    check(m, "死循环可继续推进到 DRIVING", nxt == "DRIVING", f"实得 {nxt}")

    # 状态机不越界：再跑一圈 lap 继续递增
    sm.run_laps(1)
    check(m, "继续跑第 4 圈 lap=4", sm.lap == 4, f"实得 lap={sm.lap}")


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def main():
    print("=" * 60)
    print("SmartCarcode 核心算法 host 模拟测试")
    print("=" * 60)
    for fn in (test_calc_error, test_pid, test_intersection, test_state_machine):
        fn()

    # 写 report.txt
    report_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "report.txt")
    total = PASSED + FAILED
    lines = [
        "=" * 60,
        "SmartCarcode 核心算法 host 模拟测试报告",
        f"时间: {__import__('time').strftime('%Y-%m-%d %H:%M:%S')}",
        f"Python: {sys.executable}",
        "=" * 60,
        f"汇总: PASS {PASSED} / FAIL {FAILED} / 总计 {total}",
        "-" * 60,
    ]
    lines += [
        f"{'PASS' if c else 'FAIL'}  [{mod}] {name}"
        + (f"  {detail}" if detail else "")
        for mod, name, c, detail in RESULTS
    ]
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("-" * 60)
    print(f"报告已写入: {report_path}")
    print(f"汇总: PASS {PASSED} / FAIL {FAILED} / 总计 {total}")
    print("=" * 60)

    if FAILED:
        print("存在失败用例，退出码 1")
        sys.exit(1)
    print("全部通过")
    sys.exit(0)


if __name__ == "__main__":
    main()
