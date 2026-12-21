# can-motion-hub

基于经典 CAN 500 kbps 与 FreeRTOS 的多轴运动控制中枢与跨异构节点安全联锁验证平台。

本仓库与单关节 FOC 伺服驱动器仓库（`foc-joint-servo`）共享同一份纯 C 协议与精简状态机库（`common/can_proto/`），面向异构多轴（非隔离 FOC 关节 + 真隔离闭环步进滑台）的实时调度、高负载急停延迟分布与物理故障注入验证。

## 节点与硬件拓扑

| 节点 | 主控与关键外设 | 角色与终端电阻 |
| --- | --- | --- |
| `master‑g0b1/` | `STM32G0B1CBT6`（8 MHz HSE、64 MHz SYSCLK、FreeRTOS、`TIM14`、`FDCAN1` + `TJA1051T/3`） | 主站调度、TX Queue 急停抢占（中间，拔除 120 Ω） |
| `slave‑f405/` | `STM32F405RGT6`（`TMC2209 + MT6701`、真隔离 `B0505S + CA-IS3742 + TJA1050`） | 闭环步进从站与限位/EN 切力矩（右端，保留 120 Ω） |
| `foc‑joint‑servo` | `STM32G431CBU6`（170 MHz、20 kHz FOC、`SIT1050T` 经典 CAN） | 旋转关节外部从站（左端，保留板载 120 Ω） |
| `USB‑CAN` 旁路 | PCAN 兼容 USB-CAN（500 kbps、支路 `< 15 cm`） | 70～80% 背景负载注入与自动验收（拔除 120 Ω） |

### 三维硬件拓扑与装配评审（在线交互）

> 以下视图为**桌面拓扑、五端子接线与电机同轴装配评审模型**（单文件 Three.js，可旋转、拆解与单板特写）；三板整线 60 Ω、隔离地及联调通信实测正在推进中，不作为实测验收结论。

- **在线 3D 交互打开**：[三板 CAN 联调与同轴装配三维评审](https://liucoder317.github.io/demos/can-3board-review.html)

[![三板 CAN 联调与同轴装配桌面总览](docs/assets/can-3board-review-preview.png)](https://liucoder317.github.io/demos/can-3board-review.html)

## 仓库目录结构

```text
can-motion-hub/
├── common/can_proto/   # 共享纯 C 经典 CAN 编解码与精简状态机（零 HAL 依赖，与 foc-joint-servo 同步）
├── master-g0b1/        # STM32G0B1CBT6 FreeRTOS 多轴控制中枢工程（CubeMX + Keil MDK）
├── slave-f405/         # STM32F405RGT6 真隔离闭环步进从站工程（独立净室实现）
├── docs/               # 协议规范、硬件电气核查与实测验收报告
├── tests/              # 主机端纯 C 单元测试与门禁脚本
└── tools/              # 上位机压测、急停延迟分布统计与故障注入脚本
```

## 协议与安全口径

- 11-bit CAN ID 参照 CANopen 习惯分配（`0x000` 急停广播、`0x08x` EMCY、`0x18x` TPDO 反馈、`0x20x` MIT/步进 RPDO、`0x30x` 控制管理、`0x40x` 位置 RPDO、`0x700` 主站心跳），运行轻量级二进制状态机，不运行完整 CiA 301/402 协议栈。详见 [can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md)。
- 总线 `0x000` 急停广播属于**功能级停机**，不宣称具备功能安全等级（SIL/PL STO）；实测报告严格区分“停止指令到达延迟”与“力矩切除延迟”（FOC 封波 `MOE=0` / 步进拉高 `EN`）。

## 当前状态

- [x] 仓库骨架初始化与 `common/can_proto/` 共享协议同步
- [x] `master-g0b1` STM32CubeMX 基础工程与 Keil MDK 骨架生成
- [x] `master-g0b1` FreeRTOS 任务编排与 `FDCAN1` TX Queue 驱动（双板 `G0B1 ↔ G431` 联调及 75～80% 负载 30 轮急停延迟实测 `max = 383.7 µs ≤ 1 ms`，详见 [docs/test-log.md](docs/test-log.md)）
- [ ] `slave-f405` 独立净室固件与真隔离总线接入
- [ ] 三板通电联调、70～80% 真实负载下 `100～200` / `≥ 1000` 次双轴急停延迟分布（目标 `≤ 1 ms`）与全项故障注入矩阵报告

## 许可证

本项目采用 [MIT License](LICENSE) 开源。ST HAL / CMSIS / FreeRTOS 第三方代码保留其原许可证头。
