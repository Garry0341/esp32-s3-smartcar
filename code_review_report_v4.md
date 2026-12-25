# SmartCarcode 代码审查报告（只读，v4）

> 审查范围：`main/` 全部 13 个 C 模块 + 头文件 + sdkconfig + tests
> 审查维度：硬性 bug / 功能异常 / 阻塞风险 / 内存管理风险
> **未修改任何源码**，仅指出问题与修复方向。

---

## 🔴 严重（硬性 bug / 安全隐患）

### 1. 急停(ESTOP/STOP)在「离散运动」期间完全失效，且会被覆盖
**位置**：`state_machine.c` 的 `do_start`(L260-267)、`do_pickup/do_dropoff/do_return_goods/do_approach`；`motor.c` 的 `motor_emergency_stop`(L445) / `stop_all_channels`(L406) / `start_tx`(L207-219)

**现象**：
- `motor_emergency_stop()` 物理停电机后，紧接着的下一个离散运动（`motor_move_straight` / `motor_turn` / `servo_move_wait`）里的 `start_tx` 会调用 `chan_start()` **重新 `rmt_enable` 通道**，电机立刻恢复转动——急停被「拆掉」了。
- 这些离散运动（`motor_move_*`、`motor_turn`）内部**完全不调用 `poll_events()`**，也不检查 `s_state`，所以 STOP/ESTOP 事件只能排队、等整段动作跑完才被主循环处理。
- 更糟的是 `do_start()` 末尾**无条件 `s_state = STATE_DRIVING;`**（L266），会把 ESTOP 设置的状态又覆盖回去。

**后果**：用户在任何「转弯/取货/放货/直行」过程中按下急停，小车仍会继续完成当前动作并进入下一状态，等于急停形同虚设。这在带机械臂的小车上属于**安全隐患**。

**修复方向**（不代改，供参考）：
- 在 `motor` 模块加一个「急停锁存」标志，`start_tx`/`motor_start_drive` 入口若该标志置位则直接返回（不再 enable 通道）；只有显式 `motor_resume()`（由 STOP→IDLE/START 的合法转换触发）才清除。
- 所有离散运动函数改成「小步循环 + `poll_events()`」，或在每步前后检查一个 `s_abort` 标志，被置位即提前 `return` 且**不**覆盖 `s_state`。
- 不要在 `do_*` 末尾无条件写死 `s_state`，改为「仅在未发生事件覆盖时才推进」。

> 注：连续巡线路径（`drive_until`、`enter_branch` 的循环体）设计是对的——它们 `poll_events()` 后能正确响应 STOP。问题只出在离散运动段落。

---

### 2. Web 控制台「恢复默认」会把所有参数写成「步进值」并写进 NVS
**位置**：`web_server.c` L68-93（JS）、L78 `reset()`、L85 `e.value=p[4]`

**现象**：
- 滑块数组 `P` 的第 5 个元素 `p[4]` 是**步进值**（如 `100`、`50`、`0.01`），但初始化 `e.value=p[4]` 把它当成「当前值」，且 `reset()` 是 `setParam(p[1], p[4])` —— 即点「恢复默认」实际发送的是步进值：
  - `cruise=100`、`park=50`、`accel=50`、`turn90=50`、`turn180=50`、`pickup=0`、`dropoff=0`、`ret=0`、`sp=5`、`sd=5`、`dw=0`、`lw=0`、`ki=0.01`、`kd=0.01`……
- 这些值和真实默认值（如 `turn_90≈1790`、`pickup_backup=1000`）天差地别，且 `reset()` 末尾 `await save()` 直接**落盘到 NVS**。

**后果**：点一次「恢复默认」就污染全部运动参数（小车几乎不转、不取放货），且掉电后仍生效。这是确定的功能异常。

**附带问题**：页面从未从设备读取真实参数（无 `/param` GET 接口），滑块永远显示步进值，UI 与实机状态不一致。

**修复方向**：`reset()` 应使用各参数的真实默认值常量（与 `nvs_config.c::fill_defaults` 一致），并新增 `/param` GET 让页面初始化时回填真实值。

---

## 🟠 高（功能异常 / 安全上限不一致）

### 3. 位置模式运动不钳制频率，绕过 MOTOR_MAX_SPEED 安全上限
**位置**：`motor.c` `motor_move_pulses`(L316-327)、`motor_move_differential`(L329-367)、`motor_turn`(L424)

**现象**：`build_traj` 与 `start_tx` 对传入的 `freq_hz` **不做 `MOTOR_MAX_SPEED(4000)` 钳制**，而连续模式（`motor_set_drive_freqs` L394）是会钳制的。Web UI「巡航速度」最大可设到 `6000`。

**后果**：连续巡线被限速在 4000Hz，但 `do_start`/`do_pickup` 等离散运动的 `g_params.cruise_speed`/`park_speed` 直达电机，若用户设到 5000~6000Hz，TMC2225 可能丢步/堵转。安全上限只在一半路径生效，行为不一致。

**修复方向**：在 `build_traj` 入口对 `cruise`/`freq` 统一 `clamp(MOTOR_MIN_SPEED, MOTOR_MAX_SPEED)`（连续模式同理，统一一处）。

---

### 4. `build_traj` 轨迹缓冲只从 PSRAM 分配，无回退，失败即「静默不动」
**位置**：`motor.c` `build_traj`(L105-150)，`heap_caps_malloc(..., MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)` L113

**现象**：单次行程缓冲最大 `MAX_TRAJ_PULSES=200000 × 4B = 800KB` 强制从 PSRAM 取。若分配失败（碎片/PSRAM 异常），`build_traj` 返回 NULL，`motor_move_*` 直接 return——**小车该动却不动，没有任何报错或状态回退**。
（已确认 `sdkconfig` 启用了 `CONFIG_SPIRAM=y` 八线 PSRAM，常规运行此路径没问题，故为低概率而非必然；但缺少失败处理是真实风险。）

**修复方向**：分配失败时降级到内部 `MALLOC_CAP_INTERNAL`（行程短时可行），或置 `STATE_ERROR` 并打日志，而非静默返回。

---

## 🟡 中（实时性 / 并发 / 可维护）

### 5. `web_server_log` 在 `portENTER_CRITICAL` 临界区内调用 `vsnprintf`
**位置**：`web_server.c` L118-127

**现象**：日志环形缓冲用自旋临界区（`portENTER_CRITICAL` 会**关闭本核中断**）保护，且 `vsnprintf` 这类的重函数在临界区内执行。

**后果**：格式化期间本核所有 ISR（含 RMT 发送完成回调、按键/舵机 esp_timer）被延迟。RMT 连续驱动依赖 `tx_done` ISR 在段尾(~16ms@4000Hz)及时续发，临界区过长会造成电机瞬时停顿、巡线抖动。属**实时性隐患**。

**修复方向**：临界区只保护「拷贝进环形缓冲」那几行；`vsnprintf` 拿到局部缓冲后在临界区外格式化，再 `portENTER/EXIT_CRITICAL` 仅做 memcpy 入环。或改用 `SemaphoreHandle_t` 互斥量（任务上下文足够，不会关中断）。

### 6. `g_params` / `g_calib` 跨任务读写无锁
**位置**：`web_server.c` `param_handler`(L195-234) 写 `g_params`；`state_machine.c` 与 `display_task` 读 `g_params`/`g_calib`

**现象**：httpd 任务直接写 `g_params` 各字段，状态机/显示任务并发读。Xtensa 上单条对齐 32 位读写是原子的，单字段不会「撕裂」，但**跨字段组合**（如巡线同时用 `cruise_speed` 和 `accel_rate`）可能读到一半更新的组合。

**修复方向**：用 `SemaphoreHandle_t` 包住 `g_params` 读写，或至少在 `param_handler` 里先把整包拷到局部、改完一次性 `memcpy` 回 `g_params`。

### 7. `calibration_run` 阻塞状态机最多 120s 且不响应事件
**位置**：`state_machine.c` `STATE_CALIBRATING`(L403-411) → `calibration.c` `calibration_run`(L75-151)

**现象**：校准在状态机任务内**阻塞执行**，循环里不 `poll_events()`。校准中按 ESTOP：`motor_emergency_stop` 停了电机，但循环仍空转（轮询传感器、不断 `motor_set_drive_freqs` 到一个被 disable 的通道）直到 120s 超时，返回 false 且状态机已进入 `STATE_IDLE`——期间小车逻辑处于「半停止」的尴尬态。

**修复方向**：校准循环内周期性 `poll_events()`，ESTOP/STOP 时 `motor_stop_drive()` 并直接 `return false`。

### 8. 未校准时路口检测必然失败（操作风险）
**位置**：`intersection.c` `intersection_check`(L47-77) 用 `g_calib.cross_pulses/t_pulses` 做 ±4000 脉冲窗口

**现象**：首次烧录默认 `cross_pulses=t_pulses=30000`。若真实赛道路口不在 30000±4000，光电条件满足也会被窗口否决 → 小车不停 → 一直开到丢线 → `STATE_ERROR`。

**说明**：这是预期行为（需先校准），但建议在 README/启动日志里**醒目提示「首次必须先走一次校准」**，否则用户会以为程序死了。

---

## 🟢 低（死代码 / 细节）

### 9. 声明但未实现/未调用的函数
- `intersection.h` 声明 `intersection_init(void)`，但 `intersection.c` 未实现、`main.c` 也未调用（不会链接报错，因为是未引用符号）。
- `intersection_note_position()` 已实现但全工程无调用。
- `servo_update()` 保留空实现（`servo.h` 注释说「由状态机周期调用」，实际插值由内部 esp_timer 驱动，调用它是空操作）。

### 10. `calib_data_t.crc` 字段是摆设
- `calibration.h` 有 `uint32_t crc`，但 `calibration_save/load` 从不计算/校验，永远为 0。NVS 自身有完整性，影响很小，但若想防「结构版本错乱」建议填真实 CRC。

### 11. `servo_move_wait` 的 `while(servo_is_busy())` 冗余
- `state_machine.c` L137-144：`servo_set_angle()` 本身已阻塞到 `!servo_is_busy()`，外层再 `poll_events()` 循环判断 `servo_is_busy()` 必然立即为假。功能无碍，仅冗余；建议把 `poll_events()` 放进 `servo_set_angle` 的等待循环里，才能在中途响应急停。

### 12. `servo_set_angle_async` 在 esp_timer 回调里 `xSemaphoreTake(s_mutex, portMAX_DELAY)`
- 当前 `servo_set_angle_async` 与 `servo_timer_cb` 对互斥量的获取/释放平衡，不会死锁；但「在定时器回调里用 `portMAX_DELAY` 等互斥量」是脆弱写法——若未来某处忘记 `give`，会卡死整个 esp_timer 任务（连按键扫描都停）。建议保持现状但加注释，或改用无阻塞 `xSemaphoreTake(...,0)` + 失败重试。

---

## ✅ 审查中确认「没问题」的点（给你吃定心丸）

- **`wait_done` 的「完成计数」方案是对的**：确实规避了双通道 `xEventGroupWaitBits(xClearOnExit)` 同时完成导致第二次等待死锁的经典坑；急停早退后 `free(sym)` 也安全（被停的缓冲不再被 ISR 访问，`cont_restart` 用的是静态 `s_cont_sym`）。
- **RMT 连续驱动在 ISR 内 `rmt_transmit` 续发 + `portYIELD_FROM_ISR`** 用法正确。
- **PSRAM 已启用**（`CONFIG_SPIRAM=y` 八线 80M），`build_traj` 的 PSRAM 分配在硬件上成立。
- **`nvs_config` 的 magic + blob 校验、损坏分区擦除重试**逻辑正确。
- **`sensor` 软件滤波、`line_follower` PID 钳制、`oled` 缓冲绘制**实现稳健，未发现越界/UB。
- **`int32 pos % lap_pulses` 不会为负**（pos 只增不减），取模安全。

---

## 优先级建议（先改哪条）

1. **#1 急停失效**（安全+功能，必改）
2. **#2 Web 恢复默认污染参数**（功能，必改，改 JS 即可）
3. **#3 频率未钳制**（安全上限一致性）
4. **#5 临界区里 vsnprintf**（实时性）
5. 其余按资源排期。

> 如需，我可以针对 #1 和 #2 给出最小改动的补丁版代码（仍保持只读前提下，由你决定是否落地）。
