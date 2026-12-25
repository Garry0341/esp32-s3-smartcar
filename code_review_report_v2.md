# SmartCarcode 代码复审 v2（修改后复审）

> 范围：对照上一版报告（code_review_report.md）逐条核验 + 全量重读 26 个源文件，定位残留 bug / 新引入回归 / 内存风险。
> 方式：只读审查，未修改任何代码。

---

## 一、上次问题修复确认（已改对 ✅）

| 编号 | 问题 | 修改位置 | 结论 |
|------|------|----------|------|
| A1 | 重复 `nvs_flash_init()` 启动 abort | `main.c` 删除了直接调用，仅保留 `nvs_config_init()` | ✅ 已修 |
| B1 | `wait_done` 双轮同时完成永久死锁 | `motor.c` 改用 `done_cnt` 计数（不再依赖 `xClearOnExit` 清双位） | ✅ 已修 |
| C1 | 4 个 Web 滑块死参数 | `motor_turn` 读 `turn_90/180`；`build_traj` 读 `accel_rate`；`calibration_run` 读 `calib_speed` | ✅ 已修 |
| C2 | 巡线频率无上限钳制 | `line_follower_run` 与 `cont_restart` 均钳到 `MOTOR_MAX_SPEED` | ✅ 已修 |
| C3 | 路口强依赖脉冲窗口 | `intersection_check` 改为「连续帧确认 + ±4000 宽窗口 + 无校准时退化为纯光电」 | ✅ 已缓解 |
| D1 | 急停在阻塞移动期间不即时 | `main.c` 键回调里 `KEY_STOP/ESTOP` 直接调 `motor_emergency_stop()`；`wait_done` 遇 `EVT_MOTOR_STOP` 即返回 | ✅ 已修 |
| D2 | `motor_stop_drive` 非持续模式空等 2s | 不再等待 `EVT_CONT_STOPPED`，直接 `chan_stop` + 置位唤醒 | ✅ 已修 |
| E1 | `s_status/s_log` 跨任务无互斥 | 加 `portMUX_TYPE` 临界区保护 | ✅ 已修 |
| E2 | `strncpy` 未保证 null 终止 | 改用 `snprintf(..., sizeof, "%s", ...)` | ✅ 已修 |

---

## 二、新发现 / 仍存问题

### 🔴 N1（HIGH）：残留 `EVT_MOTOR_STOP` 使下一次位置移动瞬间返回（潜在 UAF）

**位置**：`motor.c` `wait_done()`（约 227 行）与 `motor_emergency_stop()`（约 435 行）

**根因**：
`wait_done()` 把 `EVT_MOTOR_STOP` 当作「中途打断」信号，一旦检测到就 `return`。
但 `EVT_MOTOR_STOP` 这个事件位在急停/停止后**不会被清除**，而 `position` 模式移动（`motor_move_straight / motor_turn / 取放货`等）走的是 `wait_done`，并不是 `motor_start_drive`（后者会 `xEventGroupClearBits(EVT_MOTOR_STOP)`）。

**复现路径**：
1. 车在 `drive_until`（持续模式）→ 按 `KEY_ESTOP` → `motor_emergency_stop()` 置位 `EVT_MOTOR_STOP` 并 `chan_stop`；状态机切到 `STOPPED`。`drive_until` 返回时**未经过 `wait_done`**，故该位一直挂着。
2. 再按 `KEY1(START)` → `do_start()` → `motor_move_straight(HOME_EXIT_PULSES,...)` → `wait_done(2)`。
3. `wait_done` 入口 `xEventGroupWaitBits(...|EVT_MOTOR_STOP)` 立刻因残留位返回 → **move 瞬间结束**，轮子没走够距离；随后 `free(sym)`。
4. 而 `rmt_transmit` 仍在用刚被 `free` 的 `sym` 缓冲区（非 DMA 模式下 RMT 直接读用户缓冲）→ **use-after-free**。

**后果**：急停后第一次「启动/出停泊区/转向/取放货」会瞬间完成、位移严重不足，并存在缓冲区释放后被 DMA/RMT 继续读的内存风险。

**修复**（最小改动，建议加在 `wait_done` 入口）：
```c
static void wait_done(int n)
{
    xEventGroupClearBits(s_evt, EVT_MOTOR_STOP);   /* 丢弃上一次操作遗留的急停位 */
    uint32_t base_l = s_motor[MOTOR_LEFT].done_cnt;
    uint32_t base_r = s_motor[MOTOR_RIGHT].done_cnt;
    ...
}
```
这样：旧急停位被丢弃；若在 `wait` 期间**新发生**急停（位被重新置位），仍能被正确捕获并中断。与 `motor_start_drive` 的清位行为一致。

---

### 🔴 N2（HIGH / 必须实机验证）：RMT 非 DMA 单次传输符号数受 `mem_block_symbols=64` 限制

**位置**：`motor.c` `motor_init()`（`.with_dma = false`, `mem_block_symbols = 64`）与 `build_traj()`（可生成 `1..200000` 个 symbol）

**根因**：ESP-IDF RMT v5.x 在 `with_dma=false` 时，单次 `rmt_transmit` 传输的符号数受通道内置内存 `mem_block_symbols` 限制（这里=64）。而 `build_traj` 依据脉冲数生成符号，**远不止 64**（如 `HOME_EXIT_PULSES=500`、支路移动、`calibration` 整圈 `≈30000`、上限 `MAX_TRAJ_PULSES=200000`）。

**可能的两种失败模式**（取决于具体 IDF 版本实现）：
- 截断：只发送前 64 个符号 → 车移动距离严重不足（与 N1 叠加会瞬间到位）；
- `ESP_ERROR_CHECK(rmt_transmit(...))`（`start_tx` 内）因超限返回错误 → **直接 abort 重启**。

> 你的工程里 `build/` 已有 `smartcar.bin` 且「编译通过」，但**编译通过 ≠ 长行程运行正确**。该问题只有在实机跑「出停泊区 / 巡线一圈 / 取放货支路」这类 >64 脉冲的移动时才会暴露。

**验证方法（实机）**：在 `motor_move_straight` 前后打印 `motor_get_position()`，确认位移等于预期脉冲数；或临时把 `MAX_TRAJ_PULSES` 调到 64 看是否行为改变。

**修复**：将 `motor_init()` 的 RMT 通道配置改为 `.with_dma = true`（DMA 模式下无 64 符号上限，且本就是「等完成再 free」的语义，缓冲区生命周期安全）。若想保留非 DMA，则必须把轨迹按 ≤`mem_block_symbols` 分块，在 `tx_done_cb` 里续发——复杂度高，不推荐。

---

### 🟡 N3（MEDIUM）：`log_handler` 在 8KB httpd 栈上分配 6.4KB 局部数组

**位置**：`web_server.c` `log_handler()`（约 246 行）
```c
char out[LOG_BUF_LEN * (LOG_LINE_LEN + 1)];   /* 50 * 129 = 6450 字节 */
```
`httpd` 任务栈 `hc.stack_size = 8192`。仅该数组就占 6450B，叠加 `snprintf`、httpd 内部调用链，余量很小，**有栈溢出导致重启的风险**。

**修复**：改用 `httpd_resp_send_chunk()` 分块发送，或 `malloc`/`heap_caps_malloc` 分配，或把 `LOG_BUF_LEN*LOG_LINE_LEN` 直接作为一次 `httpd_resp_sendstr` 的堆缓冲（注意上限）。

---

### ⚪ N4（LOW）：`nvs_config.c` 注释失真 + 未处理 `ALREADY_OPENED`

**位置**：`nvs_config.c` 73 行注释「v5.x 重复初始化返回 `ESP_OK`（幂等）」。

事实：ESP-IDF 中 `nvs_flash_init()` 重复调用返回的是 `ESP_ERR_NVS_ALREADY_OPENED`，**不是** `ESP_OK`。当前因 `main.c` 已去掉重复调用而侥幸安全；但注释误导，且 `nvs_config_init` 只处理 `NO_FREE_PAGES/NEW_VERSION_FOUND`，一旦将来某处再调一次 `nvs_flash_init` 就会再次 abort。

**修复**：把注释改正确，并加一行防御：
```c
if (err == ESP_ERR_NVS_ALREADY_OPENED) err = ESP_OK;
```

---

### ⚪ N5（LOW）：Web `reset()` 不重置 `calib_speed` / `park_speed`

**位置**：`web_server.c` 内置 HTML 的 `P[]` 参数表无 `calib` / `park` 滑块；`reset()` 只重置 `P[]` 中的 15 项。
后果：这两个参数经由 `config.h` 默认/历史 NVS 取值，Web「恢复默认」点不动它们。属 UX 小瑕疵，非功能 bug（`param_handler` 仍接受 `calib_speed`/`park` 的手动 POST）。

---

## 三、修复优先级建议

1. **N2（先验证）** → 若确认受限，改 `.with_dma = true`（一条配置，消除整类长行程问题 + 顺带给 N1 的 UAF 风险兜底）。
2. **N1** → `wait_done` 入口加 `xEventGroupClearBits(EVT_MOTOR_STOP)`（4 行内解决）。
3. **N3** → `log_handler` 去大栈数组（防偶发重启）。
4. **N4 / N5** → 顺手改注释与 Web 复位项，低优先级。

> 结论：上一轮 9 个问题均已妥善修复；本阶段**必须先处理 N1 与 N2**，否则实机「急停后重启 / 长行程走不到位或重启」会直接挡住功能验证。
