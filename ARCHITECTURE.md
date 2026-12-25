# SmartCarcode 代码架构全链路梳理

> 目的：把"按键/Web → 判定 → 存储 → 动作执行"的整条链，按函数级信号传递理清楚，便于定位实机问题。
> 生成时间：2026-08-23 02:20（基于当前源码逐文件核对）

---

## 一、模块分层总览

| 层 | 文件 | 职责 | 关键函数 |
|---|---|---|---|
| **入口** | `main.c` | 上电初始化、按键回调、显示任务、任务创建 | `app_main` / `key_cb` / `display_task` |
| **业务** | `state_machine.c/h` | 全流程状态机（死循环演示）+ 原子动作编排 | `state_machine_task` / `drive_until` / `enter_branch` / `do_pickup` 等 |
| **业务** | `calibration.c/h` | 校准（采集+验证两圈）、出站公共动作、圆弧差动 | `calibration_run` / `calibration_exit_parking` / `action_arc_right` |
| **算法** | `line_follower.c/h` | 5 路光电偏差 + PID + 丢线保持 + 滤波限幅 + 弯道降速 | `line_follower_run` / `calc_error` / `pid` |
| **算法** | `intersection.c/h` | 路口判定（十字/丁字/边界）+ 帧确认 + 脉冲窗口 | `intersection_judge` / `intersection_check` |
| **驱动** | `motor.c/h` | 双电机 RMT、脉冲计数、位置/持续/差速/转向/急停锁存 | `motor_move_straight` / `motor_start_drive` / `motor_turn` / `motor_smooth_stop` / `motor_emergency_stop` |
| **驱动** | `sensor.c/h` | 5 路光电（GPIO8-12，黑线=1） | `sensor_get_states` / `sensor_all_white` |
| **驱动** | `servo.c/h` | 舵机 PWM + 角度平滑插值 | `servo_set_angle_async` / `servo_is_busy` |
| **驱动** | `key.c/h` | 4 按键消抖 + 长短按 | `key_cb`（回调） |
| **驱动** | `adc.c/h` | 电量检测 | `adc_battery_level` |
| **驱动** | `oled.c/h` | SH1106 中文显示 | `oled_show_main` / `oled_refresh` |
| **存储** | `nvs_config.c/h` | **运行时参数**（PID/速度/位移 mm/角度）NVS 存取 | `nvs_config_load/save/reset` |
| **存储** | `calibration.c` | **校准数据**（lap/cross/t 脉冲位置）NVS 存取 | `calibration_load/save` |
| **Web** | `web_server.c/h` | WiFi AP + HTTP（status/cmd/param/log/UI） | `web_server_start` / `param_handler` |

---

## 二、全局数据：两个"共享数据源"（存储 → 影响链）

### 1. `g_params`（runtime_params_t，main.c 定义，NVS 存取）
来源：`config.h` 默认值 → `nvs_config_load(&g_params)`（上电）→ Web 拖动滑块即改内存 → 松手 `save()` 存 NVS。
**影响面**（谁在读它）：
| 字段 | 被谁使用 |
|---|---|
| `pid_kp/ki/kd` | `line_follower_set_pid()`（main 上电 + 校准进入时） |
| `cruise_speed` | `drive_until` 巡线 base、`do_start` 出站 |
| `calib_speed` | 校准 base（钳 ≤800） |
| `park_speed` | 支路直行/转向/取放货速度（经 `mode_speed`） |
| `accel_rate` | `motor_move_*` 梯形加减速 |
| `arc_speed_mms` | `action_arc_right` 快轮速度 |
| `branch_pickup_mm / branch_dropoff_mm` | `enter_branch` 进支路直行距离 |
| `pickup_offset_mm / dropoff_forward_mm / pickup_return_mm / return_goods_mm` | 取放货/归位位移 |
| `turn_90 / turn_180` | `motor_turn` 原地转向脉冲 |
| `sensor_axle_comp` | `do_approach` 路口压线补偿脉冲 |
| `servo_pickup / servo_putdown` | 舵机放下/抬起角度 |
| `dropoff_wait_ms / loop_wait_ms` | 卸货等待 / 圈间等待 |

⚠️ **坑 1**：NVS 里存的参数会**覆盖 config.h 默认值**。改默认值后必须 Web 恢复默认/手动改，否则跑的仍是旧参数（Kp=7.8 vs 7.4 就因此踩过）。

### 2. `g_calib`（calib_data_t，calibration.c 定义，NVS 存取）
来源：`calibration_load(&g_calib)`（上电）→ `calibration_run` 跑完 `calibration_save()`。
**影响面**：
| 字段 | 被谁使用 |
|---|---|
| `lap_pulses` | `drive_until`：`pos_in_lap = pos % lap_pulses`（定位到圈内位置） |
| `cross_pulses` | `intersection_check`：十字脉冲窗口（±4000） |
| `t_pulses` | `intersection_check`：丁字脉冲窗口（±4000） |

⚠️ **坑 2**：`drive_until` 和 `intersection_check` 的判定都**强依赖校准数据**。校准数据错（如超时兜底存的值、T1 记错位置）→ 正式模式路口漏检/误检。

---

## 三、启动流程（app_main，main.c:117）

```
app_main
 ├─ nvs_config_init()        → NVS 分区初始化
 ├─ nvs_config_load(&g_params)  → 参数从 NVS 载入内存
 ├─ calibration_load(&g_calib) → 校准数据从 NVS 载入
 ├─ line_follower_set_pid(kp,ki,kd) → PID 注入巡线模块
 ├─ motor_init / sensor_init / servo_init / oled_init / adc_init / key_init(key_cb)
 ├─ state_machine_init()     → 建事件队列，状态=INIT
 ├─ servo_set_angle(抬起)    → 舵机归位
 ├─ web_server_start()       → WiFi AP + HTTP
 └─ xTaskCreate ×2
      ├─ state_machine_task（栈8K，优先级5）→ 状态机主循环
      └─ display_task（栈4K，优先级3）→ OLED + Web 状态快照（200ms）
```

---

## 四、信号流总图（按键/Web → 状态机 → 动作）

```
【输入源】
 KEY1/KEY2/KEY3/KEY4 (GPIO16/17/18/21)
 Web 按钮 (192.168.4.1: start/stop/calib/estop)
 Web 单动作调试 (straight/turn90/arc_right/servo/exit)
        │ key_cb (main.c)          │ web cmd_handler
        ▼                          ▼
 state_machine_post_event(SM_EVENT_*)   →  事件队列 s_evt_q（容量8）
        │
        ▼
 state_machine_task 主循环 (每10ms):
   poll_events() 把队列事件喂给 handle_event()：
     START → motor_resume() + STATE_START
     PAUSE → motor_stop_drive() + IDLE        （不锁存）
     STOP  → motor_stop_drive() + STOPPED     （不锁存，KEY2 已修）
     CALIB → motor_resume() + STATE_CALIBRATING
     ESTOP → motor_emergency_stop() + STOPPED （锁存，仅 KEY4）
   switch(s_state) 执行对应动作函数
```

**按键回调（main.c key_cb）与状态机的关系**：
- KEY1 → START（IDLE/STOPPED/ERROR 时）或 PAUSE（运行中）
- KEY2 → **直接 motor_stop_drive() + 发 STOP**（修复后不锁存）
- KEY3 → 发 CALIB（入口 motor_resume 解锁）
- KEY4 → **直接 motor_emergency_stop()（锁存）+ 发 ESTOP**

⚠️ **坑 3（已修 02:20）**：KEY2 的回调原来直接 `motor_emergency_stop()`（锁存），与状态机 STOP 分支（不锁存）语义冲突——**按 KEY2 会误锁存 → 校准报 "aborted by estop" → 后续动作全被拒**。这是"没按 KEY4 却 abort"的主嫌疑。

---

## 五、执行模式（KEY1）完整链路

状态机按序流转，每圈固定序列：

```
STATE_START
  └─ do_start()
       └─ calibration_exit_parking(spd)      ← 动作1：出站
            ├─ motor_start_drive(spd,spd)    ← 持续直行
            ├─ 循环读 sensor_get_states 等"全黑"
            ├─ motor_smooth_stop()           ← 斜坡滑停
            ├─ action_arc_right()            ← 动作6：圆弧差动右转（4179/597脉冲）
            └─ motor_reset_position()        ← 归零（环线起点）
STATE_DRIVING
  └─ drive_until(TARGET_CROSS)               ← 动作2：巡线到十字路口
       ├─ 每10ms: sensor → line_follower_run → motor_set_drive_freqs
       ├─ intersection_check(states, pos%lap) 判十字
       └─ 命中 → motor_smooth_stop() → APPROACH_CROSS
STATE_APPROACH_CROSS
  └─ do_approach() → motor_move_straight(sensor_axle_comp)  ← 压线补偿
STATE_CROSS_ALIGN
  └─ enter_branch()                          ← 动作：进支路
       ├─ action_arc_right()                 ← 差动右转90°（圆弧）
       ├─ motor_move_straight(branch_pickup_mm) ← 直行固定距离
       └─ motor_turn(180)                    ← 动作4：原地掉头（车尾朝货）
STATE_PICKUP
  └─ do_pickup()                             ← 动作7/8+5：取货
       ├─ servo_move_wait(放下) → motor_move_straight(-pickup_offset_mm) → servo_move_wait(抬起)
       └─ s_goods_carrying = true
STATE_LEAVE_CROSS
  └─ leave_branch()                          ← 动作1变体：出支路
       ├─ motor_start_drive → 循环等"全黑"（环线）
       ├─ motor_smooth_stop() + action_arc_right() ← 圆弧回环线
STATE_DRIVING → drive_until(TARGET_T)        ← 巡线到丁字
STATE_APPROACH_T → do_approach()
STATE_T_ALIGN → enter_branch()（入站距离 branch_dropoff_mm）
STATE_DROPOFF
  └─ do_dropoff()                            ← 卸货+叉回
       └─ 下降→前进卸货→抬起→等待→下降→后退叉回→抬起
STATE_LEAVE_T → leave_branch() → STATE_BACK_TO_CROSS
STATE_BACK_TO_CROSS → drive_until(TARGET_CROSS)
STATE_RETURN_GOODS → do_return_goods()（前进放回货架）
STATE_LEAVE_GOODS → leave_branch()
STATE_BACK_TO_HOME → drive_until(TARGET_T)   ← 空载返回
STATE_LOOP_WAIT → 等待 → s_lap++ → STATE_START（死循环）
```

**阻塞方式**：所有 `motor_move_*` / `servo_move_wait` / `calibration_exit_parking` 都是**阻塞调用**（状态机任务里跑），运行中按键通过 `poll_events()`（drive_until 循环内）或 ISR 级直接停车响应。

⚠️ **坑 4**：`drive_until` 里 `pos_in_lap = pos % g_calib.lap_pulses`——**若校准数据 lap 不对，路口窗口全错**；且巡线丢线 500ms（`LINE_LOST_TIMEOUT_MS`）即进 ERROR。

---

## 六、校准模式（KEY3）完整链路

```
STATE_CALIBRATING → calibration_run(&c)（阻塞，可跑2圈）
  ├─ line_follower_set_pid(g_params 当前 PID)   ← 校准=整定跑道，用 Web 参数
  ├─ base = min(calib_speed, 800)
  ├─ calibration_exit_parking(base)             ← 出站：全黑→滑停→圆弧右转→归零
  ├─ motor_start_drive(lf,rf)                   ← 进入巡线
  └─ 主循环（10ms）：
       ├─ [中断检查] motor_is_estop_latched() → 立即失败退出
       ├─ sensor_get_states + pos
       ├─ intersection_judge(st)                ← 纯光电判定（无脉冲窗口！）
       │    ├─ CROSS（全黑）→ 记 cross=pos（仅第一次，phase1）
       │    └─ T（CH4黑&CH1白）→ 记 T1（pos>500）；再遇 T 且已 T1 →
       │         phase1: lap_pulses=pos, 保存, 进验证圈（重置 T1/cross）
       │         phase2: done → 校准成功
       ├─ 防抖：in_intersection（进路口处理一次，离开才重置）
       ├─ [丢线] sensor_all_white 3s → 校准失败（两圈都查）
       ├─ line_follower_run + motor_set_drive_freqs  ← 巡线控制
       └─ [超时] phase1 120s / phase2 60s 或 pos>4×LAP
              → cross&t 齐则兜底保存；否则 "calibration fail"
  └─ 完成：calibration_save → STATE_IDLE
```

**校准数据格式**（calib_data_t）：`lap_pulses`（整圈）/ `cross_pulses`（十字位置）/ `t_pulses`（丁字位置）/ crc。
**T1 语义**：第一个 T（pos>500）＝放货点丁字；**T2（第二个 T）＝回到起点＝整圈**，`lap_pulses = T2 的 pos`。

⚠️ **坑 5**：T 判定（`intersection.c`）现为 **CH4 黑 且 CH1 白**（放宽后覆盖 S[00110]/S[00111]/S[01111]）——**右弯道若出现 S[00110]（CH3+4 黑）形态会被误判成 T**。当前日志显示弯道形态是 S[00101]（CH4 白）安全，但实机轨迹变化时存在误判风险。

⚠️ **坑 6**：校准 phase1 只在"第二个 T"时保存。若**第一个 T 被漏检/误检**（弯道误判为 T 记了错位置，或真 T 形态没触发），圈长/路口位置全错，验证圈必然脱轨。

---

## 七、巡线 10ms 控制环（line_follower_run 信号传递）

```
sensor_get_states() → bool[5]（1=黑）
   ↓
line_follower_calc_error(states)
   权重 CH1=-2, CH2=-1, CH3=0, CH4=+1, CH5=+2
   err = sum(weight)/n × 50   → -100~+100（>0 线偏右；全白=0）
   ↓
丢线保持：全白时 err=上次偏差（继续往线消失方向找）
   ↓
line_follower_pid(err, dt_ms)   ← dt 是真实毫秒差（约10ms）
   out = Kp×err + Kd×(err-prev)/dt + (Ki 条件积分)
   ↓
低通滤波 corr（系数0.25）
   ↓
限幅 ±300（最大差速 4:1）
   ↓
弯道降速：base≥1000Hz 且 |err|≥50 → base×85%/70%（斜坡渐变150Hz/帧）
   ↓
L = base + corr / R = base - corr（钳制 MIN=100 / MAX=4000）
   ↓
motor_set_drive_freqs(L,R)   → RMT 持续差速
```

⚠️ **坑 7**：`err` 只有 7 个离散级（0/±25/±50/±75/±100）。`S[00101]`（CH3+5）→ err=50 → corr=300（Kp=7.4 上限）→ 差速 4:1；但 `S[00110]`（CH3+4）→ err=25 → corr=185 → **差速只有 2.2:1**——若这是弯道，转弯不足会划大弧（视觉上像"直行"）。**这是"弯道直行"观感的机理**：同是右侧黑，CH4 参与时 err 只有一半。

⚠️ **坑 8**：校准速度 500Hz < 1000Hz → **弯道降速对校准不生效**（设计如此），校准全靠 PID 硬转。

---

## 八、路口判定（intersection.c）

```
intersection_judge(states)（纯光电，顺序判定）：
  全黑(11111)            → INT_CROSS（十字）
  CH4黑 && CH1白         → INT_T（丁字，2026-08-23 放宽）
  CH4&&CH5 黑            → INT_BOUND_RIGHT
  CH1&&CH2 黑            → INT_BOUND_LEFT
  其他                   → INT_NONE

intersection_check(states, pos_in_lap)（drive_until 用）：
  judge → 连续2帧确认 → 脉冲窗口（±4000，围绕 g_calib 位置）→ 返回
  ※ 无校准数据（cross/t ≤0）时退化为纯光电
```

---

## 九、存储链路总结（改动 → 生效路径）

| 改什么 | 路径 | 什么时候生效 |
|---|---|---|
| Web 拖 PID/速度/位移 | `/param` → g_params 内存 → 下次调用读 | 巡线/动作函数每次调用都读，**即时生效** |
| Web 松手自动保存 | `/save` → NVS | 断电/重启后保留 |
| KEY3 校准 | calibration_save → NVS（calib 命名空间） | 下次上电 calibration_load → drive_until/intersection_check 用 |
| 改 config.h | 需重新编译烧录 | 但 **NVS 旧值会覆盖新默认**（坑 1） |

**参数流方向**：`config.h 默认值 → NVS（掉电保持）→ g_params/g_calib 内存 → 各函数每次读取`。
**关键**：没有"参数变更通知"机制——各函数都是**使用时读当前值**，所以 Web 改参数即时影响下一个动作/下一帧巡线。

---

## 十、当前已知薄弱点清单（按严重度）

| # | 位置 | 问题 | 状态 |
|---|---|---|---|
| 1 | main.c key_cb KEY2 | 直接 motor_emergency_stop（锁存），与状态机 STOP 冲突 → "没按急停却 abort" | ✅ 已修（02:20） |
| 2 | intersection T 判定 | CH4黑&CH1白 放宽后，右弯道 S[00110] 形态有误判 T 风险 | ⚠️ 观察中（日志暂安全） |
| 3 | drive_until 位置窗口 | 依赖 g_calib.lap/cross/t，校准数据错则全错 | ⚠️ 依赖校准质量 |
| 4 | err 量化 | S[00110] 判 err=25 → 弯道差速仅 2.2:1，转弯不足"像直行" | ⚠️ 需实机确认 |
| 5 | 校准两圈耗时 | 500Hz 一圈 85s，两圈近 3 分钟 | 建议 Web 调到 800Hz |
| 6 | xQueueReceive assert | 偶发崩溃（queue.c:1540），曾出现 2 次 | 未定位 |
