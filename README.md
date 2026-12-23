# can-motion-hub

基于经典 CAN 500 kbps 与 FreeRTOS 的多轴运动控制主站与跨节点安全联锁工程。

本仓库与单关节 FOC 伺服仓库（`foc-joint-servo`）共用同一份纯 C 协议与状态机库（`common/can_proto/`），面向异构多轴（非隔离 FOC 旋转关节 + 板载隔离闭环步进滑台）的周期调度、高负载急停延迟分布与故障注入验证。

## 节点与硬件拓扑

| 节点 | 主控与外设 | 角色与终端电阻 |
| --- | --- | --- |
| `master‑g0b1/` | `STM32G0B1CBT6`（8 MHz HSE → 64 MHz、FreeRTOS、`TIM14` 时基、`FDCAN1` TX Queue + `TJA1051T/3`） | 多轴主站调度与急停抢占（中间节点，拔除 `H2` `120 Ω`） |
| `slave‑f405/` | `STM32F405RGT6`（`TMC2209 + MT6701`、板载隔离 `B0505S + CA-IS3742 + TJA1050`） | 闭环步进从站与限位 / `EN` 切力矩（右端节点，保留 `H7` `120 Ω`） |
| `foc‑joint‑servo` | `STM32G431CBU6`（170 MHz、20 kHz FOC、`SIT1050T` 经典 CAN） | 外部旋转关节从站（左端节点，保留板载 `R15` `120 Ω`） |
| `PCAN‑USB` 旁路 | PCAN 兼容 USB-CAN（500 kbps，支路 `< 15 cm`） | 70～80% 背景填充帧注入与抓包统计（拔除 `120 Ω`） |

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

## 协议与安全边界

- 11-bit CAN ID 参照 CANopen 习惯分配（`0x000` 急停广播、`0x08x` EMCY、`0x18x` TPDO 反馈、`0x20x` / `0x211` 控制与预留力矩帧、`0x30x` 控制管理、`0x40x` 位置控制、`0x700` 主站心跳），运行轻量级二进制状态机，不运行完整 CiA 301/402 协议栈。详见 [can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md)。
- 总线 `0x000` 急停广播属于**功能级停机**，不宣称具备功能安全等级（SIL/PL STO）；实测报告区分“停止指令到达延迟”与“力矩切除延迟”（FOC 封波 `MOE=0` / 步进拉高 `EN`）。
- **未验证边界**：受控 Bus-Off 物理短接注入延后至具备专用限能夹具后再测（不直接短接 `CANH – CANL`，也不以拔线冒充）；当前 `F405` 为配置 A 原厂无 `PB13` 回读飞线、三板共用 24 V 分线器共参考地（`1.3 Ω`）；无外置相电流探头，`F405` 512 样机械停稳导出与 `≥ 1000` 次长尾分布归入后续深化项。

## 当前进度

- [x] 仓库骨架初始化与 `common/can_proto/` 共享协议同步
- [x] `master-g0b1` FreeRTOS 主站任务编排、`FDCAN1` TX Queue 驱动与双板高负载实测
- [x] `slave-f405` 闭环步进/安全/CAN 固件、双轴主站调度扩展（9 套主机单测、Cppcheck 23 编译单元、双板 Keil `0E/0W`）
- [x] `slave-f405` 单板电气与功能冒烟（`60.5 Ω` / `B0505S 5.22 V` / `ENN 3.3 V` / 复触回零 / 1000～5000 Hz 闭环 / 看门狗与堵转）
- [x] 三板通电联调、75～80% 负载 `30` 轮与 `100` 轮双轴急停延迟分布（`G431 max 400.2 µs` / `F405 max 380.2 µs ≤ 1 ms`，`PB9` `399 万`拍 `max 28.08 µs`）及跨节点故障注入矩阵（详见 [docs/test-log.md](docs/test-log.md)）
- [ ] 具备专用限能夹具后补测受控 Bus-Off 物理短接，以及 `≥ 1000` 次长尾与第 5 层机械停稳导出深化

## 许可证

本项目采用 [MIT License](LICENSE) 开源。ST HAL / CMSIS / FreeRTOS 第三方代码保留其原许可证头。
