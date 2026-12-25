# SmartCarcode — ESP32-S3 智能沙盘小车

> **30 秒大白话导读**：这是一台基于 **ESP32-S3-N16R8** 的自动巡线叉车小车。车头 5 颗光电传感器盯紧地面黑线，两个 42 步进电机靠平滑加减速稳稳走直线/过弯，车尾装了一个 180° 舵机当小叉臂——**它会自己从停泊区出发 → 去十字路口取货 → 送到 T 字路口卸下等 2 秒再叉回 → 送回货架归位 → 回到停泊区掉头准备下一圈**。车上自带 OLED 小屏、4 个物理按键，还开了个手机能连的 WiFi 网页后台调 PID 和位移参数（改完存 NVS，不用重新烧程序）。

### 模块运转图

```text
  地面黑线 / 路口横线
         │
         ▼
  5 路光电传感器 (GPIO8~12) ──► 加权重心 + PID 纠偏 (line_follower.c)
                                       │
  4 物理按键 (GPIO16~21) ─────► 主状态机 (state_machine.c) ◄─── 路口判定 + 脉冲窗口 (intersection.c)
  (启动/停止/校准/急停)                │                              ▲
                                       ├──► RMT 步进电机 (motor.c)     │ 自动校准/存取
                                       │    左/右 42 步进 + 16 细分     ▼
                                       ├──► 尾舵机叉臂 (servo.c)    NVS 参数记忆 (nvs_config.c)
                                       ├──► OLED 屏幕 (oled.c)         ▲
                                       └──► WiFi AP 网页 (web_server.c) ┘  (手机/电脑实时调参)
```

### 给未来 AI 的接手卡片

- **核心入口文件**：
  - 总参数与引脚表：`main/config.h`（所有硬件引脚、轮径 67mm、细分 16、PID、默认 WiFi 占位密码都在这里）
  - 主流程与状态机：`main/main.c`、`main/state_machine.c`
  - 运动与执行：`main/motor.c`（RMT 平滑加减速 + 急停锁存）、`main/servo.c`
  - 感知与算法：`main/sensor.c`、`main/line_follower.c`、`main/intersection.c`、`main/calibration.c`
  - 交互与配置：`main/web_server.c`、`main/nvs_config.c`、`main/oled.c`、`main/key.c`、`main/adc.c`
- **本机工具链**：`C:\Espressif`（ESP-IDF v5.3，目标芯片 `esp32s3`）。双击/命令行入口：`build.bat`、`build_all.py`、`flash.bat`、`listen.bat`。
- **修改后怎么验证**：
  - 算法逻辑先在 PC 端跑 `python tests/run_tests.py`（host 模拟验证，不碰硬件）。
  - 固件编译：`build.bat` 或 `idf.py build`（确保零报错）；烧录前先核对 `flash.bat` 的 `PORT=COMx`。
  - 实机验证前确认 `main/config.h` 里的 `TEST_MODE` 已改回 `0`。
- **绝对不能踩的坑**：
  1. **GPIO35/36/37 被 N16R8 的 Octal PSRAM 占用，绝对不能接外设**；GPIO0 为下载启动脚也不要当普通 IO。
  2. **两电机 EN 并联共用 GPIO3**（低电平使能），GPIO6 留给电压 ADC 分压采样。
  3. **急停锁存不能绕过**：`motor_emergency_stop()` 置位后，所有位置/持续运动必须被拒绝，只有 `motor_resume()` 才能解除。
  4. **`main/config.h` 中的 `PID_KD_DEFAULT` 当前为 `0.0f`**（实机 10ms 周期下 kd 易微分爆炸），调参别盲目加大 kd。
  5. **不要把默认 WiFi 密码当作生产密码**：开源前已脱敏为 `12345678`。

---

## 一、需求确认摘要（2026-08-20 与用户逐项确认，23 项无遗留）

| 主题 | 结论 |
|---|---|
| 轮径 | 67mm（实测；商家 65 弃用） |
| 电机使能 | 两电机 EN 并联共用 GPIO3；GPIO6 留给电压 ADC |
| 舵机角度 | 0°=放下（取/放货）、180°=抬起（运货）；角度宏+Web 可调 |
| 低压保护 | 不做（宏仅占位）；电压只用于电量显示 |
| 默认控制模式 | PID（Kp=1.5 / Ki=0 / Kd=0.3 初始，Web 可调） |
| 巡线算法 | 自研加权重心+PID（不引第三方库，host 模拟验证） |
| 加减速 | RMT 例程式平滑加减速（梯形/分段线性均可，平滑即可） |
| 循环演示 | 死循环；KEY2 停止/退出；每圈 v2 序列见下 |
| 放货点 | 十字路口=取货点，T 字路口=放货点（停泊区） |
| 路口判定 | 按文档判定表字面实现 + 光电/脉冲双条件确认，实机校准 |
| 校准 | 慢速一圈记录十字/T 路口/整圈脉冲，存 NVS |
| 项目路径 | D:\SmartCarcode（无中文，英文命名） |
| 交付标准 | ①编译零报错 ②烧录成功 ③实机测试（用户执行，我出指引） |

### 循环演示·每圈动作序列（v2，已确认）
1. 停泊区出发：车头朝外，直接前进 → 右转进环线（顺向）
2. 十字路口(取货)：停车 → 右转 90° 进支路 → 巡线到末端横线停车 → 原地转 180°（车尾朝货）→ 舵机下降 → 后退叉货 → 抬升
3. 回环线：车头已朝外不用掉头 → 直接出支路 → 右转 90° 回环线
4. T字路口(放货)：停车 → 右转 90° 进停泊区支路 → 巡线到末端横线停车 → 转 180°（车尾朝内）→ 下降 → 前进卸货 → 抬升 → 等待 2s → 下降 → 后退叉回 → 抬升
5. 送回归位：直接前进出停泊区 → 环线 → 再进货物区 → 停车 → 转 180°（车尾朝货架）→ 下降 → 前进放回 → 抬升
6. 返回：出货物区 → 环线 → 回停泊区 → **转 180° 朝外停车**（舵机无动作）
7. 等待 2s → 下一圈（死循环；KEY2 退出）

## 二、团队分工（team: smartcar-dev）

| 角色 | 负责人 | 职责 |
|---|---|---|
| 项目负责人 / 架构师 | team-lead | 架构设计、接口契约（全部 .h）、集成、最终编译验证 |
| 需求分析 | team-lead | 23 项需求澄清、验收标准落地 |
| 驱动开发 | team-lead + dev-peripherals | motor / sensor / servo / oled / key / adc |
| 算法开发 | team-lead | line_follower / intersection / calibration |
| 业务开发 | team-lead | state_machine / web_server / main |
| 测试验证 | tester | host 模拟验证（PID/状态机/路口）、编译检查、烧录指引 |

协作方式：**接口契约先行**（架构师先定全部 .h 与 config.h）→ 驱动/算法/业务并行开发 → lead 统一集成 → tester 验证 → 每阶段向用户汇报；执行中遇到新不确定点，**先向用户确认再继续**。

## 三、实施计划

| Phase | 内容 | 状态 |
|---|---|---|
| 1 | 项目骨架 + config.h + 驱动层（motor/sensor/servo/oled/key/adc） | 进行中 |
| 2 | 巡线偏差+PID、路口检测 | 待开始 |
| 3 | 脉冲定位/转向/路口补偿 | 待开始 |
| 4 | 自动校准 + NVS | 待开始 |
| 5 | WiFi AP + Web UI | 待开始 |
| 6 | 状态机 + main 集成 + host 模拟 + 编译 | 待开始 |

## 四、构建与烧录

**方式一（推荐）：双击脚本**
- 编译：双击 `D:\SmartCarcode\build.bat`（首次约 5-10 分钟）
- 烧录：先改 `flash.bat` 里的 `PORT=COM3` 为实际端口（设备管理器查看），再双击

**方式二：命令行（PowerShell）**
```powershell
. C:\temp\idf-env.ps1
cd D:\SmartCarcode
idf.py build
idf.py -p COMx flash monitor
```

> 注意：agent 沙箱内编译需用 `C:\temp\build_all.py`（Python 层注入工具链 PATH，
> 解决沙箱子进程 PATH 快照问题）；沙箱 safe-delete 每回合有删除上限，
> 构建系统删临时文件被拦时需新开回合重试。

## 五、实机测试指引（测试阶段由用户执行）

（Phase 6 完成后由测试工程师补充：校准流程、参数微调清单、常见问题）

## 六、文件结构

```
SmartCarcode/
├── CMakeLists.txt
├── sdkconfig.defaults
├── main/
│   ├── CMakeLists.txt
│   ├── config.h          # 全部预定义参数（可改）
│   ├── main.c            # 主入口
│   ├── motor.c/h         # RMT 步进电机驱动（平滑加减速）
│   ├── sensor.c/h        # 5 路光电
│   ├── servo.c/h         # 舵机 PWM（角度插值）
│   ├── oled.c/h          # SH1106 显示
│   ├── key.c/h           # 4 按键
│   ├── adc.c/h           # 电压检测（电量）
│   ├── line_follower.c/h # 巡线偏差+PID
│   ├── intersection.c/h  # 路口检测
│   ├── calibration.c/h   # 自动校准
│   ├── nvs_config.c/h    # 校准数据 NVS 存取
│   ├── state_machine.c/h # 状态机
│   └── web_server.c/h    # WiFi AP + HTTP
└── tests/                # host 模拟验证（PC 端）
```

## 七、代码审查修复记录（2026-08-20，依据 code_review_report.md）

| 编号 | 问题 | 修复 |
|---|---|---|
| A1 | main.c 与 nvs_config_init 重复调用 nvs_flash_init | 删除 main.c 重复调用，单点初始化（v5.x 重复调用幂等返回 ESP_OK，已核实源码） |
| B1 | **wait_done 双轮同时完成→事件位被一起清除→永久死锁（整车卡死）** | 改用「完成计数 done_cnt」判断，彻底规避按位清除陷阱 |
| C1 | turn_90/180、accel_rate、calib_speed 是死参数（Web 调了无效） | motor_turn 读 g_params.turn_90/180（90°/180° 精确取值）；build_traj 读 g_params.accel_rate；校准读 g_params.calib_speed |
| C2 | 巡线输出频率无上限→高速丢步/堵转 | 新增 MOTOR_MAX_SPEED=4000，line_follower_run 与持续驱动（start/set_freqs/ISR 续发）均钳制 |
| C3 | 路口检测强依赖脉冲窗口，校准偏即漏检冲过路口 | 增加连续 2 帧光电确认滤抖 + 窗口放宽至 ±4000（无校准数据时退化为纯光电采信） |
| D1 | 急停/停止在阻塞式移动期间响应延迟 | KEY2/KEY4 回调直接调 motor_emergency_stop()（电机层立即刹车，事件组唤醒等待者） |
| D2 | motor_stop_drive 非持续模式空阻塞 2 秒 | 改为即时停止（不再等待 EVT_CONT_STOPPED） |
| E1 | s_status/s_log 跨任务无互斥（数据竞争） | 加 portMUX 临界区保护（快照复制，临界区内不做网络 IO） |
| E2 | strncpy 不保证 null 终止（潜在越界） | 改 snprintf 保证终止 |
| F1 | 注释"每5拍约1s"与实际 400ms 不符 | 注释修正 |

> F2（Web 无鉴权）：演示场景可接受，如需安全可后续加简单令牌。

### v2 复审修复（code_review_report_v2.md）

| 编号 | 问题 | 处理 |
|---|---|---|
| N1 | 急停后 EVT_MOTOR_STOP 残留 → 下次位置移动瞬间返回 + sym 缓冲 UAF | wait_done 入口先清残留位（本次移动期间新急停仍能捕获）✅ |
| N2 | RMT 非 DMA 长传输受限疑虑 | **查证 v5.3 源码：非 DMA 走 ping-pong+ISR 自动续编，支持长 symbol**；且 S3 仅 1 个 DMA 通道、两电机无法都用 DMA → 保持现状，实机需验证位移 |
| N3 | log_handler 在 8KB httpd 栈放 6.4KB 数组（溢出风险） | 改堆分配 malloc ✅ |
| N4 | nvs 注释失真（v1/v2 报告的 ALREADY_OPENED 在 v5.3 不存在，源码核实幂等返回 ESP_OK） | 注释修正为准确描述 ✅ |
| N5 | Web「恢复默认」不覆盖校准/定位速度 | 参数表补 calib_speed/park 滑块 ✅ |

**实机验证建议（N2）**：烧录后先在 OLED/串口核对 `POS:` 位移——出停泊区(500脉冲)/转向90°(≈1790)/取放货(1000)应分别对应预期脉冲，若位移严重不足再联系排查。

### v3 复审优化（code_review_report_v3.md，全部非阻塞项已处理 ✅）

v3 结论：历史 13 项问题全部正确修复、无新硬性缺陷。剩余 4 项小优化全部完成：
1. `wait_done` 入口一并清除残留的完成位（消除一次空轮询）
2. `motor_stop_drive` 与 `motor_emergency_stop` 合并公共 `stop_all_channels()`（消除重复）
3. 转向速度改读 `g_params.park_speed`——Web「定位速度」滑块现在可以调转向快慢（无需新增字段）
4. 更新过时注释

### v4 复审修复（code_review_report_v4.md，12 项全部处理 ✅，编译通过）

| 编号 | 问题 | 处理 |
|---|---|---|
| 🔴 1 | **急停在离散运动中失效**：急停后下一个离散动作会重新 enable 通道继续转；do_start 无条件覆盖状态 | 电机层加**急停锁存**：`motor_emergency_stop` 置位后所有位置/持续运动被拒（start_tx/start_drive 入口检查）；`motor_resume()` 由状态机 START 事件清除 |
| 🔴 2 | **Web「恢复默认」把步进值当默认值写进 NVS**（点一次参数全毁） | 参数表每项加真实默认值（与 fill_defaults 一致），reset 用默认值；新增 **GET /param** 接口，页面加载回填真实值 |
| 🟠 3 | 位置模式运动不钳频率（绕过 MOTOR_MAX_SPEED） | build_traj 入口统一钳制 [fmin, MAX] |
| 🟠 4 | 轨迹缓冲只从 PSRAM 分配，失败静默不动 | PSRAM 失败降级内部 RAM，仍失败才报错返回 |
| 🟡 5 | 日志 vsnprintf 在关中断临界区内（延迟 RMT 续传 ISR） | 格式化移出临界区，临界区只做 memcpy 入环 |
| 🟡 6 | g_params 跨任务读写可能读到撕裂组合 | param_handler 改「快照-修改-一次性写回」 |
| 🟡 7 | 校准阻塞 120s 不响应事件 | 校准循环每 10ms 检查急停锁存，触发即停并退出 |
| 🟡 8 | 未校准就启动必然漏检路口（操作风险） | 启动日志醒目提示先 KEY3 校准 |
| 🟢 9 | intersection_init 声明未实现；servo_update 注释误导 | 补实现；注释修正 |
| 🟢 10 | calib_data_t.crc 是摆设 | save 填 XOR 校验和，load 校验不匹配回退默认 |
| 🟢 11 | servo_move_wait 冗余（阻塞后空轮询） | 改 async 启动 + 轮询（舵机移动中也能响应急停） |
| 🟢 12 | 舵机定时器回调 portMAX_DELAY 等锁（脆弱） | 改无阻塞 take，拿不到跳过本 tick |

> 审查确认的「没问题」项：wait_done 计数方案、RMT ISR 续发、PSRAM 分配、nvs magic 校验、传感器滤波、PID 钳制、取模安全。

---

## 八、版本、附件与脱敏说明

- **当前 Git Tag**：`v1.0.0`
- **补充文档与 3D 打印结构件清单**：
  - `docs/需求文档.txt`：完整开发需求文档（含沙盘布局、硬件选型、引脚约束与初始参数）
  - `hardware/零部件22.stl`、`hardware/零部件23.stl`、`hardware/零部件24.stl`：小车配套 3D 打印结构件 STL 文件
- **脱敏说明**：`main/config.h` 与 `docs/需求文档.txt` 中的 WiFi AP 热点（SSID：`smartcar`）默认密码已统一脱敏为占位值 `12345678`，实机烧录前请自行修改为你的密码。
