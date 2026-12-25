# SmartCarcode 代码复审 v3（只读，未修改代码）

> 复审时间：2026-08-20
> 范围：对照 v2 报告指出的 N1–N5（及更早 A1/B1/C1/C2/C3/D1/D2/E1/E2）逐条核验，并扫描是否引入新问题。
> 结论：**所有历史问题均已正确修复，未发现新的硬性 bug / 死锁 / 阻塞性内存问题。**

---

## 一、历史问题修复核验（全部 ✅）

| 编号 | 问题 | 修复位置 | 核验结果 |
|------|------|----------|----------|
| A1 | 重复 `nvs_flash_init` 启动 abort | `main.c:102` 仅调一次（`nvs_config_init` 内部已做），`nvs_config.c:64-79` 仅处理真实错误 | ✅ 已修，注释同步修正 |
| B1 | `wait_done` 双轮同时完成死锁 | `motor.c` 改用 `done_cnt` 计数判完成（line 232-238），不再依赖位的按次清除 | ✅ 已修，计数方案彻底规避死锁 |
| C1 | Web 死参数（turn/accel/calib_speed） | `motor_turn` 读 `g_params.turn_90/turn_180`（motor.c:421-429）；`build_traj` 读 `g_params.accel_rate`（motor.c:320）；`calibration_run` 读 `g_params.calib_speed`（calibration.c:80/89） | ✅ 已修，已读有效 |
| C2 | 巡线输出频率无上限 | `line_follower_run` 上下限均钳制（line 100-103） | ✅ 已修 |
| C3 | 路口脉冲窗口过窄漏检 | `INTERSECT_WINDOW_PULSES=4000`（intersection.c:20），且无校准数据时退化为纯光电（line 64） | ✅ 已修 |
| D1 | 急停/停止在阻塞移动期间不即时 | `wait_done` 捕获 `EVT_MOTOR_STOP` 提前返回（motor.c:244-246）；`handle_event` 统一 `motor_emergency_stop` 即时刹车（state_machine.c:104/109/118） | ✅ 已修 |
| D2 | `stop_drive` 非 cont 模式空等 2s | `motor_stop_drive` 改为即时停（motor.c:404-416），不再 `xEventGroupWaitBits(EVT_CONT_STOPPED)` | ✅ 已修 |
| E1 | status/log 跨任务无互斥 | `s_web_mux` 临界区保护 `s_status`/`s_log`（web_server.c:110, 120-126, 134-142, 254-262） | ✅ 已修 |
| E2 | `strncpy` 未保证 null 终止 | 改用 `snprintf(..., sizeof(...), "%s", ...)`（web_server.c:135-136） | ✅ 已修 |
| N1 | `wait_done` 残留 `EVT_MOTOR_STOP` 致下次移动瞬间返回（UAF 风险） | `wait_done` 入口 `xEventGroupClearBits(s_evt, EVT_MOTOR_STOP)`（motor.c:231） | ✅ 已修，逻辑正确 |
| N3 | `log_handler` 8KB 栈上 6.4KB 数组 | 改为 `malloc` 到堆（web_server.c:247, 265），并加了空指针保护 | ✅ 已修 |
| N4 | nvs 注释称重复初始化返回 ESP_OK 不实 | 注释已改为准确描述 v5.x 幂等行为，并给前瞻性防御说明（nvs_config.c:73-76） | ✅ 已修 |
| N5 | Web 恢复默认不含 calib_speed/park | 前端 `reset()` 遍历全部 17 个参数 `setParam`+`save`（web_server.c:78） | ✅ 已修 |

---

## 二、重要修正：N2 论断需收回（非 DMA 支持超长传输）

**v2 报告曾断言**：`with_dma=false` 且 `mem_block_symbols=64` 时，单次 `rmt_transmit` 受 64 符号限制，长行程会被截断或 abort。

**经查阅 ESP-IDF v5.3 官方文档核实，该论断不准确**：
- 非 DMA 模式下 `mem_block_symbols` 控制通道专用内存块大小（最小 48）。
- 单次 `rmt_transmit`（非循环）通过 **编码器多次调用 + ping-pong 软件续传**，可发送远超该块大小的符号（数千乃至更多）；此限制仅针对 `loop_count != 0` 的循环传输。
- 因此 `with_dma=false` + `mem_block_symbols=64` **本身可以传长轨迹**，不会截断或 abort。

**你这次的改动（`build_traj` 把符号放 PSRAM，motor.c:113-114）解决的是内存容量问题**——长行程（如 500~数万符号）若用栈/内部 SRAM 会溢出，放 PSRAM 是正确的。传输链路本身没问题。

**剩余建议（非阻塞，属优化）**：
- `mem_block_symbols=64` 偏小：高速（cruise 4000Hz）时每 64 符号约 16ms 触发一次 TX_END 中断做续传，中断频率偏高。可调大到 `256` 或 `512` 降低中断负载。
- 符号放 PSRAM：ping-pong 续传时 copy encoder 在 ISR 上下文读 PSRAM，有轻微 cache 开销（无功能问题）。
- 若想进一步降中断/提稳健，**最稳的方案是开 `with_dma=true`**（ESP32-S3 支持；PSRAM 可被 GDMA 访问）。但当前 non-DMA 已可行，非必须。
- **仍建议实机验证一次长行程位移精度**：在 `motor_move_straight(N, ...)` 前后打印 `motor_get_position()`，确认落点位移 ≈ N 脉冲（验证加减速轨迹与续传完整性）。此验证手法独立于 DMA 与否。

---

## 三、本轮新扫出的小问题（非阻塞，建议优化）

> 以下均为代码质量/可维护性项，不影响功能与稳定性，按需处理。

1. **`wait_done` 入口建议顺手清除 `EVT_LEFT_DONE|EVT_RIGHT_DONE`**（motor.c:231 附近）
   当前只清 `EVT_MOTOR_STOP`。持续模式（cont）下每次段完成都会置位 done_bit 且无人清除；进入位置移动时这些残留位会让第一次 `xEventGroupWaitBits` 立即返回一次（因循环随后重新按 `done_cnt` 判定，注释说"无害"属实，但多一次空轮询）。清掉更干净，与计数方案语义一致。

2. **`motor_stop_drive` 与 `motor_emergency_stop` 代码几乎重复**（motor.c:404-416 vs 438-449）
   两者都做 `chan_stop + 清标志 + set EVT_MOTOR_STOP|EVT_CONT_STOPPED`。可合并为一个内部函数，减少维护分歧。

3. **转向速度硬编码 `MOTOR_PARK_SPEED`，Web 无对应滑块**（motor.c:432, 434）
   `motor_turn` 用宏常数而非 `g_params` 字段，转向快慢不可在线调。若希望可配，可新增 `turn_speed` 参数并加 Web 滑块。当前属设计选择，非 bug。

4. **`state_machine.c:104` 注释过时**
   注释写"stop_drive 在非持续模式下会空等，不用它"，但 `motor_stop_drive` 已改为即时停（不再空等）。PAUSE 现用 `motor_emergency_stop` 也 OK，但该注释描述的是旧行为，建议更新以免误导后续维护。

---

## 四、仍需实机验证的项（代码静态审查无法替代）

| 项 | 原因 | 验证手法 |
|----|------|----------|
| 长行程位移精度 | RMT 续传 + 梯形轨迹完整性只能在实机体现 | `motor_move_straight` 前后读 `motor_get_position()` |
| 急停后恢复 | 急停残留位已清，但恢复流程（STOPPED→START→do_start）需确认 RMT 重新 `rmt_enable` 正常 | 急停后重新 START，观察是否正常出停泊区 |
| 路口检测鲁棒性 | 依赖现场光电与轨迹，±4000 窗口是否过宽/过窄需现场标定 | 实机跑 1~2 圈，看是否误判/漏判路口 |
| 巡线 PID 实机整定 | 默认 kp=1.5/ki=0/kd=0.3 仅为初值 | 观察偏离修正是否过冲/抖动，按需调 Web 滑块 |

---

## 五、总评

本轮修改质量高：历史 13 个问题（含 2 个上轮新增的 N1/N2-N5 相关）全部正确修复，且**未引入新的硬性缺陷**。代码当前的阻塞风险已清零，剩余都是性能调优与可维护性层面的小建议。可以进入实机联调阶段，重点按第四节的"长行程位移精度"和"急停恢复"两项先验证，再整定巡线 PID。
