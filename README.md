# can-motion-hub · 异构多轴 CAN 运动控制与安全联锁中枢

面向具身机器人与机电设备的异构多执行器协同控制，基于经典 CAN 500 kbps 与 FreeRTOS 构建一主两从（旋转关节 FOC 伺服 + 板载隔离闭环步进滑台）的周期调度、高负载急停抢占与跨节点安全联锁工程。

本仓库与单关节伺服仓 [foc-joint-servo](https://github.com/liucoder317/foc-joint-servo) 逐字节共用 `common/can_proto/` 纯 C 协议与精简六态机，聚焦架构分层、并发风险收敛与可复现台架取证。

## 架构规划与风险收敛

- **主从分层与协议复用**：`STM32G0B1` 主站基于 FreeRTOS 拆分为安全保护、5 ms 周期调度与串口遥测三任务；统一编排 `G431` 旋转关节与 `F405` 直线滑台，主机端先跑 9 套 C 单测、Cppcheck 23 编译单元与双板 Keil `0E/0W` 门禁。
- **并发与高负载抢占收敛**：`FDCAN1` 启用 TX Queue 为 `0x000` 急停广播预留专用发送槽；配合单调故障代次 `fault_gen` 与极短 `PRIMASK` 临界区，杜绝清故障并发旧使能引发 ABA 误启动，75～80% 负载下 100/100 轮双轴切力矩均 `≤ 1 ms`。
- **跨节点故障互锁与冷启动收敛**：单节点断电/失联双向跨板锁存，主站停跳双轴独立进入 `0x0C` 锁存，主站断电冷重启 6 ms 内同步锁存不自启，必须完成两步解锁方可重新使能。

## 节点与硬件拓扑

| 节点 | 主控与外设 | 角色与终端电阻 |
| --- | --- | --- |
| `master-g0b1/` | `STM32G0B1CBT6`（8 MHz HSE → 64 MHz、FreeRTOS、`TIM14` 时基、`FDCAN1` TX Queue + `TJA1051T/3`） | 多轴主站调度与急停抢占（中间节点，拔除 `H2` `120 Ω`） |
| `slave-f405/` | `STM32F405RGT6`（`TMC2209 + MT6701`、板载隔离 `B0505S + CA-IS3742 + TJA1050`） | 闭环步进从站与限位 / `EN` 切力矩（右端节点，保留 `H7` `120 Ω`） |
| `foc-joint-servo` | `STM32G431CBU6`（170 MHz、20 kHz FOC、`SIT1050T` 经典 CAN） | 外部旋转关节从站（左端节点，保留板载 `R15` `120 Ω`） |
| `PCAN-USB` 旁路 | PCAN 兼容 USB-CAN（500 kbps，支路 `< 15 cm`） | 70～80% 背景填充帧注入与抓包统计（拔除 `120 Ω`） |

### 系统分层与安全联锁架构

![can-motion-hub 多轴运动控制主站与跨节点安全联锁架构](docs/assets/can_system_architecture.svg)

## 当前实测基线与边界（2026-12-23～24 三板联调）

> **实测范围**：以下台架数据覆盖 **`master-g0b1 + foc-joint-servo + slave-f405` 三板同时通电联调**（`F405` 为配置 A 原厂无改线；单板隔离断电测得 `OL`，三板共用 24 V 分线器联调实测 `G0B1 P1-1 ↔ F405 U12-2 = 1.3 Ω`，按板载隔离芯片、联调共参考地台架口径记录）。完整记录见 [docs/test-log.md](docs/test-log.md)。

| 验证项 | 实测结果 | 口径与说明 |
| --- | --- | --- |
| 电气检查与 F405 单板冒烟 | 整线 `60.5 Ω`、单板隔离 `OL`、`B0505S = 5.22 V`、复位 `ENN = 3.3 V`；复触回零 `err=+0 step`，`1000～5000 Hz` 闭环误差 `±1～2 step` | 含 `wdg_rpdo` 回 `IDLE`、`wdg_sess 300 ms` 锁 `0x0C`、堵转 `+187 WARN → +208 0x0A` 封波清 `HOMED` |
| 三板静默与双轴联动 | 60 s `IDLE` 静默（`310 fps`）零 `0x401/0x202`、零错帧；双轴 `610 fps` 同步定位（G431 `0.011 rad` / F405 `30.01 → 9.99 mm`） | 同步复现 `G431 fault=7` 跨板锁存 `F405` 与主动急停防误复位两步解锁 |
| 75～80% 高负载 100 轮双轴急停 | `100 / 100` 全配对：**`G431 MOE=0 max 400.2 µs`（P50 `249.8` / P95 `370.1`）**；**`F405 ENN↑ max 380.2 µs`（P50 `239.2` / P95 `360.4`）** | `12 MS/s` 逻辑分析仪直采，`G0B1 PA15` 入槽 → 从站切力矩严格上界（`≤ 1.0 ms`，0 超标）；`TEC/REC/LEC/RF0L/drop/gap/overrun` 全为 `0`，任务栈 `25%/36%/41%` |
| 同步测得从站全 ISR | `G431 PB9` **`3,994,415` 拍**：`P95 11.25 µs`，`P99 26.17 µs`，**`max 28.08 µs`**（`< 50.0 µs`） | 覆盖完整 `ADC1_2_IRQHandler`（含写 `CCR` 与 `1 kHz` 慢环），0 overrun |
| 三板跨节点故障矩阵 | `G431` 断电离线跨板锁存 `F405`；`F405` 活动态失联跨板锁存 `G431`；主站停跳双轴独立 `0x0C` + 冷重启 `6 ms` 同步锁存不自启；拔单端 `120 Ω` 短线零错帧 | 受控 Bus-Off 物理短接按红线延后至有限能夹具 |
| 主机单测与目标编译 | 9 套主机 C 测试、13 项生成区回归、16 个 C99/C11 头文件独立编译、Cppcheck 23 编译单元、54 项链接负例全通过 | 双板 Keil ARMCC V5.06 编译均 `0E / 0W`（`slave-f405` `RW_IRAM2=0`，四级嵌套栈 `1,568 ≤ 2,457 B`） |

### 三维硬件拓扑与装配评审（在线交互）

> 以下视图为**桌面拓扑、五端子接线与电机同轴装配评审模型**（单文件 Three.js，可旋转、拆解与单板特写），用于方案与布线核对，不替代台架实测结论。

- **在线 3D 交互打开**：[三板 CAN 联调与同轴装配三维评审](https://liucoder317.github.io/demos/can-3board-review.html)

[![三板 CAN 联调与同轴装配桌面总览](docs/assets/can-3board-review-preview.png)](https://liucoder317.github.io/demos/can-3board-review.html)

## 仓库目录结构

```text
can-motion-hub/
├── common/can_proto/   # 共享纯 C 经典 CAN 编解码与状态机（不直接依赖芯片外设驱动，与 foc-joint-servo 逐字节同步）
├── master-g0b1/        # STM32G0B1CBT6 FreeRTOS 多轴主站工程（CubeMX + Keil MDK）
├── slave-f405/         # STM32F405RGT6 闭环步进从站工程（CubeMX + Keil MDK，独立实现）
├── docs/               # 协议规范、硬件接线基线与台架实测日志
├── tests/              # 主机端纯 C 单元测试、回归脚本与检查入口
└── tools/              # 仓库分层/卫生检查、双轴急停循环压测与延迟统计脚本
```

## 主机验证

在仓库根目录运行 `powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1` 执行完整主机回归。

日常调试可在 `tests/run_tests.ps1` 后加参数：`-List` 查看分组，`-Suite test_stepper_motion` 只跑指定套件（多个名称用英文逗号连接），`-Module slave` 跑模块测试与对应静态检查（master / slave / can）。只检查模块可用 `python -B tools/check_repo.py --module slave`。局部结果标记为 `PARTIAL`，分组不自动推断全部依赖。涉及安全联锁、共享协议、跨模块接口、影响范围不明或交付前，运行无参数完整主机回归；目标编译和实机验收另计。

## 协议与安全边界

- 11-bit CAN ID 参照 CANopen 习惯分配（`0x000` 急停广播、`0x08x` EMCY、`0x18x` TPDO 反馈、`0x20x` / `0x211` 控制与预留力矩帧、`0x30x` 控制管理、`0x40x` 位置控制、`0x700` 主站心跳），运行轻量级二进制状态机，不运行完整 CiA 301/402 协议栈。详见 [can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md)。
- 总线 `0x000` 急停广播属于**功能级停机**，不宣称具备功能安全等级（SIL/PL STO）；实测报告区分“停止指令到达延迟”与“力矩切除延迟”（FOC 封波 `MOE=0` / 步进拉高 `EN`）。
- **未验证边界**：受控 Bus-Off 物理短接注入延后至具备专用限能夹具后再测（不直接短接 `CANH – CANL`，也不以拔线冒充）；当前 `F405` 为配置 A 原厂无 `PB13` 回读飞线、三板共用 24 V 分线器共参考地（`1.3 Ω`）；无外置相电流探头，`F405` 512 样机械停稳导出与 `≥ 1000` 次长尾分布归入后续深化项。

## 当前进度

- [x] 仓库骨架与 `common/can_proto/` 双仓共享协议同步
- [x] `master-g0b1` FreeRTOS 三任务主站、`FDCAN1` TX Queue 抢占与主机离线门禁（9 套 C 测试 + Cppcheck 23 单元 + 双板 Keil `0E/0W`）
- [x] `slave-f405` 闭环步进/回零/堵转固件与单板电气冒烟实测通过
- [x] 三板通电联调、75～80% 负载 100 轮双轴急停分布与跨节点故障注入矩阵全过（详见 [docs/test-log.md](docs/test-log.md)）
- [ ] 具备专用限能夹具后补测受控 Bus-Off 物理短接，以及 `≥ 1000` 轮长尾与第 5 层机械停稳导出深化

## 许可证

本项目采用 [MIT License](LICENSE) 开源。ST HAL / CMSIS / FreeRTOS 第三方代码保留其原许可证头。
