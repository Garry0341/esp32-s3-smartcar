#!/usr/bin/env python3
"""SmartCarcode 校准日志 PID 整定分析。
用法: python analyze_log.py [日志文件]
从校准日志提取 err（偏差），统计修正效果与振荡，辅助整定 Kp。
"""
import sys
import os
import re

def latest_log():
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
    logs = sorted([f for f in os.listdir(d) if f.endswith('.txt')]) if os.path.isdir(d) else []
    return os.path.join(d, logs[-1]) if logs else None

path = sys.argv[1] if len(sys.argv) > 1 else latest_log()
if not path or not os.path.isfile(path):
    print('no log file found'); sys.exit(1)

errs = []
pos0 = None
for line in open(path, encoding='utf-8', errors='ignore'):
    m = re.search(r'pos=(\d+) S\[(\d{5})\] err=(-?\d+)', line)
    if m:
        errs.append(int(m.group(3)))

if len(errs) < 5:
    print('not enough samples:', len(errs)); sys.exit(1)

n = len(errs)
abs_avg = sum(abs(e) for e in errs) / n
mx = max(abs(e) for e in errs)
# 符号变化次数 = 振荡/抖动指标
changes = sum(1 for i in range(1, n)
              if errs[i] > 0 > errs[i-1] or errs[i] < 0 < errs[i-1])
# 连续同方向最长（跑偏持续时间）
cur = run_max = 1
for i in range(1, n):
    cur = cur + 1 if errs[i] == errs[i-1] and errs[i] != 0 else 1
    run_max = max(run_max, cur)

print('=== PID 整定分析 ===')
print('log:', path)
print('err samples:', n)
print('avg |err|   : %.1f   (越小越贴合线)' % abs_avg)
print('max |err|   : %d     (100=单边传感器全丢)' % mx)
print('sign changes: %d     (越多=越振荡/蛇形)' % changes)
print('longest run : %d     (连续同偏差=修正跟不上)' % run_max)

print()
print('=== 判读建议 ===')
if changes > n * 0.4:
    print('Kp 偏大：err 频繁变号 → 车蛇形振荡，请调小 Kp')
elif abs_avg > 40:
    print('Kp 偏小：偏差大且持续 → 修正不足易丢线，请调大 Kp')
elif run_max > 8:
    print('Kp 偏小：同向偏差持续过久 → 调大 Kp')
else:
    print('Kp 基本合适：偏差小、振荡少')
print('（Web 页调 Kp 后重新校准，再跑本脚本对比）')
