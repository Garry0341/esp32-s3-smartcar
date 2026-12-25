# SmartCarcode 代码审查报告（只读）

> 审查范围：`main/` 全部 13 个 C 模块 + 头文件。未改动任何代码。
> 审查目标：硬性 bug、功能异常、阻塞风险、内存/线程安全隐患。
> 严重程度：🔴 致命/启动阻塞　🟠 硬性 bug/死锁　🟡 功能异常　🔵 阻塞/响应　⚪ 内存/并发　⚪ 次要

---

## 🔴 A. 致命 / 启动阻塞（不修则设备起不来）

### A1. 重复 `nvs_flash_init()` → 启动即 abort（最优先）
- **位置**：`main.c:98` 与 `nvs_config.c:66`（经 `nvs_config_init()`）
- **根因**：`app_main` 先调一次 `nvs_flash_init()`（main.c:98），紧接着 `nvs_config_init()`（main.c:99）里又调一次 `nvs_flash_init()`。ESP-IDF 第二次调用会返回 `ESP_ERR_NVS_ALREADY_OPENED`，但 `nvs_config_init()` 只处理了 `NO_FREE_PAGES` / `NEW_VERSION_FOUND`，随即执行 `ESP_ERROR_CHECK(err)`（nvs_config.c:73）。
- **后果**：`ESP_ERROR_CHECK` 遇到非 `ESP_OK` 直接 `esp_system_abort` → 设备反复重启，永远到不了后续初始化/任务创建。**这是当前最可能导致“上电起不来”的 bug。**
- **建议**：删掉 `main.c:98` 那一处 `nvs_flash_init();`（保留 `nvs_config_init()` 内的即可），或在 `nvs_config_init()` 里把 `ESP_ERR_NVS_ALREADY_OPENED` 也视为“已初始化成功”放行（`if (err == ESP_OK || err == ESP_ERR_NVS_ALREADY_OPENED) return;`）。

---

## 🟠 B. 硬性 Bug / 死锁

### B1. `wait_done()` 双电机同时完成 → 状态机任务永久挂死
- **位置**：`motor.c:218-228`（被 `motor_move_straight` / `motor_turn` / `motor_move_differential` 共用）
- **根因**：`xEventGroupWaitBits(s_evt, L|R|STOP, xClearOnExit=pdTRUE, xWaitForAll=pdFALSE, portMAX_DELAY)`。
  当左右轮脉冲相等（直行/原地转向/对称差速，全是常态）时，两轮几乎同时发完，`tx_done_cb` 分别置位 `EVT_LEFT_DONE` 与 `EVT_RIGHT_DONE`。第一个 `xEventGroupWaitBits` 返回时，`xClearOnExit=pdTRUE` 会把**掩码内所有已置位比特一次性清空**（L 和 R 都被清掉）。循环进入第二次 `wait_done` 时，L/R 都已被清、且电机已停不会再来回调 → `portMAX_DELAY` **永久阻塞**，状态机任务（prio 5）卡死，整车失控。
- **后果**：直行/转向/进出支路等高频路径存在随机死锁，表现为“车突然不动、按键/Web 全无响应”。
- **建议**：不要用 `xClearOnExit=pdTRUE` 做“按次完成”计数。改为：① 各自维护 `volatile bool done_left/done_right`，回调里置位、调用方轮询并**手动 clear**；或 ② `xClearOnExit=pdFALSE` + 每次 `xEventGroupClearBits` 只清对应那一位；或 ③ 用 `xEventGroupSync`/单独 completion flag。核心是“清哪一位只清哪一位”。

---

## 🟡 C. 功能异常（逻辑正确但行为不符合预期）

### C1. 死参数：4 个 Web 滑块调了完全无效（已 grep 确认只写不读）
- **位置**：写入在 `web_server.c:204/206/210/211`，默认填值在 `nvs_config.c:45/47/53/54`；**读取方不存在**。
- **根因**：
  - `g_params.turn_90` / `g_params.turn_180` → `motor_turn()` 实际用的是编译期宏 `TURN_90_PULSES` / `TURN_180_PULSES`（`motor.c:74,399`）。
  - `g_params.accel_rate` → `build_traj()` 用的是宏 `MOTOR_ACCEL_RATE`（`motor.c:299,318`）。
  - `g_params.calib_speed` → `calibration_run()` 用的是宏 `MOTOR_CALIB_SPEED`（`calibration.c:79`）。
- **后果**：用户在 Web 控制台拖动「转向90°/180°」「加速度」「校准速度」**毫无效果**，调参是假的。这是会直接被用户发现的“功能异常”。
- **建议**：要么让 `motor_turn` / `build_traj` / `calibration_run` 改为读取 `g_params.*`；要么从 Web UI 与 `runtime_params_t` 里删掉这些字段，避免误导。

### C2. 巡线输出频率无上限钳制 → 高速失步
- **位置**：`line_follower.c:98-104`、`motor_start_drive`/`motor_set_drive_freqs`（`motor.c:359,374`）。
- **根因**：输出只做了 `>= MOTOR_MIN_SPEED` 下限钳制，无上限。PID 输出上限 3200 + 巡航基准（Web 最高 6000）可叠加到 ~6000+ Hz。
- **后果**：步进电机在过高频率下力矩骤降、丢步/堵转，巡线质量下降甚至跑飞。非崩溃类，但影响实机可用性。
- **建议**：在 `line_follower_run` 与 `motor_start_drive` 增加上限钳制（如 `MOTOR_MAX_SPEED`，可设为 ~3000~4000）。

### C3. 路口检测强依赖脉冲窗口，校准一偏就漏检冲过路口
- **位置**：`state_machine.c:171,173`、`intersection.c:41-57`。
- **根因**：`drive_until` 用 `pos % g_calib.lap_pulses` 与 `cross_pulses`/`t_pulses` 做 `±2000` 脉冲窗口比对。一旦 `lap_pulses` 校准漂移、或圈内位置因打滑错位，路口即便光电满足也会被 `intersection_check` 退回 `INT_NONE`。
- **后果**：车直接冲过十字/T 路口，后续取/放货流程全乱。**完全依赖校准质量**，鲁棒性差。
- **建议**：窗口比对只作“防误判”二次确认，光电硬条件（5 路全黑 / 右两路+左三路白）满足时应优先采信；或放宽窗口、加“连续 N 帧确认”替代单一脉冲门限。

---

## 🔵 D. 阻塞风险 / 响应性

### D1. 急停/停止在“阻塞式位置移动”期间不即时
- **位置**：状态机任务在 `motor_move_*` 内 `wait_done` 阻塞（`motor.c:303,341`），期间**不调用 `poll_events`**；事件只 `xQueueSend` 入队不处理。
- **后果**：KEY_ESTOP / STOP 要等当前动作跑完才生效。长动作（如 `leave_branch` 的 `s_branch_in_pulses` 直行）期间，急停有明显延迟——对“紧急停止”是安全隐患。
- **建议**：把**阻塞式位置移动**也改成“启动传输 + 周期内轮询 `poll_events()`”的非阻塞模式（类似 `drive_until`），或至少让 `key_cb` 走中断/DMA 直发急停标志，移动循环每拍检查。

### D2. `motor_stop_drive()` 在非持续驱动模式会空阻塞 2 秒
- **位置**：`state_machine.c:108-111`（STOP）、`:102-106`（PAUSE）→ 调 `motor_stop_drive()`；`motor.c:380-394`。
- **根因**：`motor_stop_drive()` 末尾 `xEventGroupWaitBits(s_evt, EVT_CONT_STOPPED, pdTRUE, pdTRUE, pdMS_TO_TICKS(2000))`。`EVT_CONT_STOPPED` 只在 cont 模式被 ISR 或 `motor_emergency_stop` 置位；当车处于**位置模式或空闲**时永远不会被置，于是**最长阻塞 2000ms 超时**才继续。
- **后果**：空闲/动作中误触 STOP/PAUSE → 状态机卡 2 秒；且 STOP 处理顺序“先 stop_drive(可能2s) 再 emergency_stop”冗余且有害。
- **建议**：`handle_event` 的 STOP/PAUSE **直接调 `motor_emergency_stop()`**（它立即 `chan_stop` 并置 `EVT_MOTOR_STOP`），删掉前置的 `motor_stop_drive()`；或给 `motor_stop_drive()` 加“仅 cont 模式才等待”的守卫。

---

## ⚪ E. 内存 / 线程安全

### E1. `s_status` / `s_log` 跨任务无互斥 → 数据竞争
- **位置**：`web_server.c:106-107`（全局），`web_server_update_status()`（display_task 写，:124-136）、`status_handler`/`log_handler`（httpd 任务读，:152-165,233-246）；`s_log_idx` 读写亦无原子保护。
- **根因**：display_task 与 httpd 任务（ESP32 双核可能并行）对同一全局结构做无锁读写。
- **后果**：读到的 `state/action/speed/pos` 或日志可能是“撕裂”的中间值；属并发隐患（当前结构体小、影响多为显示错乱，但属不规范）。
- **建议**：对 `s_status` 与 `s_log` 加 `portMUX`/`mutex`，或用 `portENTER_CRITICAL` 保护环形索引；或改用 `std::atomic` 等价（`volatile`+关中断）保证单写单读一致性。

### E2. `strncpy` 未保证 null 终止（潜在越界）
- **位置**：`web_server.c:129-130`。
- **根因**：`strncpy(s_status.state, state_str, sizeof(s_status.state)-1)` 当 `state_str` 长度恰等于缓冲长度时不写入 `\0`，后续 `snprintf` 读该字段会越界扫到相邻内存。
- **后果**：当前最长状态串 "LEAVE_GOODS"(11) < 16，暂未触发；但属潜伏隐患。
- **建议**：改为 `snprintf(s_status.state, sizeof(s_status.state), "%s", state_str);` 保证终止。

---

## ⚪ F. 次要 / 可改进
- **F1**：`display_task` 注释“每 5 拍(约1s) 更新 Web”（main.c:80），实际是 `tick%2` ≈ 400ms（main.c:81），注释与实现不符。
- **F2**：Web AP 开放无鉴权，连上 WiFi 即可控制小车（安全项，非崩溃）。
- **F3**：`key.c` 回调经 esp_timer 任务上下文调用 `xQueueSend`（非 FromISR），方向正确，无 ISR 误用问题——这点写法是 OK 的。
- **F4**：`enter_branch` 末尾 `motor_turn(180)` 同样走差速（B1 死锁路径），受 B1 影响。

---

## 优先修复顺序建议
1. **A1**（启动 abort）— 否则设备跑不起来。
2. **B1**（双电机完成死锁）— 高频路径随机挂死，整车失控。
3. **D2**（stop_drive 2s 阻塞）+ **D1**（急停不即时）— 响应与安全。
4. **C1**（死参数）— 用户必发现“调参无效”。
5. **E1/E2**（并发/null 终止）— 稳定性与规范。
6. **C2/C3/F** — 实机效果与细节打磨。

> 注：以上均为静态审查结论，未实际烧录运行。B1 死锁与 D1 响应延迟属“时序相关”，建议在实机上用长直行/大角度转向 + 高频 STOP 复现验证。
