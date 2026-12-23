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

## 当前实测基线与边界（2026-12-19～21）

> **实测范围**：以下台架数据仅覆盖 **`master-g0b1 ↔ foc-joint-servo` 双板通电联调**；`slave-f405` 全程未插电（仅保留 `H7` 作为无源右端 `120 Ω` 端接），不代表三板通电联调完成。完整记录见 [docs/test-log.md](docs/test-log.md)。

| 验证项 | 实测结果 | 口径与说明 |
| --- | --- | --- |
| 断电电气检查 | 整线 `CANH – CANL` `63.2 Ω`（拔 `H7` 为 `128.8 Ω`）；未插电 `F405` `MESS_GND` 对地 `OL` | 扣表笔底数 `0.3 Ω`，双端 `120 Ω` 在位且板内隔离未穿通 |
| 稳态通信与任务栈 | `0x181` 约 `390,297` 帧、`0x700` `9,777` 帧、`0x401` `27,455` 帧，`TEC/REC/LEC/RF0L/drop` 全为 `0` | `500 kbps` 实跑；FreeRTOS 任务栈峰值 `safety 25% / control 34% / cli 40%` |
| 闭环定位与故障联锁 | `6283 ↔ 0 mrad` 往返正常、越界拒收；`fault=7` 触发跨板 `0x000` 锁存；主站冷重启约 `6 ms` 同步锁存 | 使能锚定无瞬跳；急停后须按 `clear_estop → reset 1` 两步回 `IDLE` |
| 75～80% 高负载 30 轮急停 | `30 / 30` 全配对：**`min 149.3 / P50 237.9 / P95 378.9 / max 383.7 µs`**（`≤ 1.0 ms`） | `24 MS/s` 逻辑分析仪直采，`G0B1 PA15` 入槽到 `G431 PA15 MOE=0` 上界口径；高频切换期滚码跳号 `gap +28`，零错帧/零丢安全帧 |
| 同步测得从站全 ISR | `G431 PB9` `884,757` 拍：`P95 11.13 µs`，`P99 25.96 µs`，**`max 28.00 µs`**（`< 50 µs`） | 覆盖完整 `ADC1_2_IRQHandler`（含写 `CCR` 与 `1 kHz` 慢环），0 overrun |
| 主机单测与静态检查 | 9 套主机 C 测试全绿、13 项生成区回归通过、16 个 C99/C11 头文件独立编译通过、Cppcheck 23 个编译单元 0 报错 | 双板联调期 `master-g0b1` Keil ARMCC V5.06 编译 `0E / 0W`（Flash `28,796 B` / SRAM `27,024 B` / MSP `2,048 B`） |

### 三维硬件拓扑与装配评审（在线交互）

> 以下视图为**桌面拓扑、五端子接线与电机同轴装配评审模型**（单文件 Three.js，可旋转、拆解与单板特写），用于方案与布线核对，不作为三板通电实测结论。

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
└── tools/              # 仓库分层/卫生检查、急停循环压测与延迟统计脚本
```

## 协议与安全边界

- 11-bit CAN ID 参照 CANopen 习惯分配（`0x000` 急停广播、`0x08x` EMCY、`0x18x` TPDO 反馈、`0x20x` / `0x211` 控制与预留力矩帧、`0x30x` 控制管理、`0x40x` 位置控制、`0x700` 主站心跳），运行轻量级二进制状态机，不运行完整 CiA 301/402 协议栈。详见 [can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md)。
- 总线 `0x000` 急停广播属于**功能级停机**，不宣称具备功能安全等级（SIL/PL STO）；实测报告区分“停止指令到达延迟”与“力矩切除延迟”（FOC 封波 `MOE=0` / 步进拉高 `EN`）。
- **未验证边界**：受控 Bus-Off 物理注入延后至具备专用限能夹具后再测（不直接短接 `CANH – CANL`，也不以拔线冒充）；`slave-f405` 隔离电源 `B0505S` 输出与四级测地核查、三板通电联调以及双轴高负载急停分布均待实板验证。

## 当前进度

- [x] 仓库骨架初始化与 `common/can_proto/` 共享协议同步
- [x] `master-g0b1` FreeRTOS 主站任务编排、`FDCAN1` TX Queue 驱动与 `G0B1 ↔ G431` 双板高负载实测（30 轮急停 `max = 383.7 µs`，见 [docs/test-log.md](docs/test-log.md)）
- [x] `slave-f405` CubeMX 工程骨架、闭环步进/安全/CAN 底层驱动接入及双轴主站调度安全联锁扩展（9 套主机单测与 Cppcheck 23 个编译单元全通过）
- [ ] `slave-f405` 单板上电自检（`B0505S ≤ 5.25 V` 与四级测地核查）及三板通电并线联调
- [ ] 70～80% 真实负载下 `100～200` / `≥ 1000` 次双轴急停延迟分布（`G431 MOE=0` 与 `F405 EN` 拉高，目标 `≤ 1 ms`）及完整故障注入矩阵

## 许可证

本项目采用 [MIT License](LICENSE) 开源。ST HAL / CMSIS / FreeRTOS 第三方代码保留其原许可证头。
