# can-motion-hub · 异构多轴 CAN 运动控制与安全联锁中枢

面向具身机器人与机电设备的异构多执行器协同控制，基于 **FreeRTOS** 与 **经典 CAN 500 kbps** 构建一主两从（`STM32G0B1` 主站统一编排 `G431` 旋转关节 FOC 伺服与 `F405` 隔离闭环步进滑台），聚焦多任务实时调度、高总线负载硬抢占急停与跨节点故障互锁。

> 配套单关节伺服仓：[foc-joint-servo](https://github.com/liucoder317/foc-joint-servo)（逐字节共用 `common/can_proto/`） · [在线 3D 拓扑评审](https://liucoder317.github.io/demos/can-3board-review.html) · [共享 CAN 协议 v1](docs/can_bus_protocol_v1.md) · [三板完整台架日志](docs/test-log.md)

## 高负载急停抢占与实时预算实测

![三板 75～80% 负载 100 轮双轴急停切力矩延迟分布、G431 399 万拍全 ISR 预算与三板栈水位](docs/assets/03_estop_and_isr_benchmarks.png)

| 验证维度 | 核心实测结果 | 测试工况与口径 | 证据 |
| --- | --- | --- | --- |
| 高负载双轴急停 | G431 **max 400.2 µs** · F405 **max 380.2 µs** | 75～80% 负载 100/100 轮（≤ 1.0 ms），12 MS/s 直采，0 超标 0 错帧 | [实测图](docs/assets/03_estop_and_isr_benchmarks.png) · [日志](docs/test-log.md) |
| 并发全 ISR 预算 | 399 万拍 **max 28.08 µs**（P95 11.25 µs） | 高负载联调期间同步采 G431 全 ISR（< 50 µs），0 overrun | [实测图](docs/assets/03_estop_and_isr_benchmarks.png) · [日志](docs/test-log.md) |
| 跨节点故障互锁 | 单板断电/失联双向锁存 · 冷重启 **6 ms** 同步锁 | 主站停跳双轴独立 300 ms 锁 `0x0C`，重上电 2 s 不自启，须两步解锁 | [状态机图](docs/assets/04_cia402_safety_state_machine.png) · [日志](docs/test-log.md) |
| 三板联动与栈水位 | 60 s 静默 0 错帧 · **610 fps** 双轴同步定位 | G431 定位 0.011 rad / F405 30.01→9.99 mm；任务栈 25% / 36% / 41% | [日志](docs/test-log.md) |
| 闭环步进从站 | 复触回零 **err = 0 step** · 闭环 **±1～2 step** | 1000～5000 Hz 往返；堵转超 200 步封波锁 `0x0A` 并清回零标志 | [日志](docs/test-log.md) |
| 工程门禁与编译 | **9 套**主机 C 单测 · Cppcheck **23 单元** 0 告警 | 双板 Keil 均 **0E / 0W**；54 项链接负例与 16 头文件自包含全过 | [日志](docs/test-log.md) |

## 核心工程亮点

- **FreeRTOS 三任务分层与协议复用**：`STM32G0B1` 主站拆分为安全保护、5 ms 周期调度与串口遥测三任务，统一驱动旋转关节伺服（`G431`）与闭环步进滑台（`F405`）；双仓逐字节共用零 HAL 纯 C 协议与精简六态机（`common/can_proto/`）。
- **高负载硬抢占与防 ABA 并发安全**：`FDCAN1` 启用 TX Queue 为 `0x000` 急停广播预留专用发送槽；配合单调故障代次 `fault_gen` 与极短 `PRIMASK` 临界区，杜绝清故障并发旧使能引发 ABA 误启动，75～80% 负载下双轴切力矩稳压在 **0.400 ms** 内（距 1 ms 门限留出 2.5× 余量）。
- **跨节点双向互锁与两步安全复位**：任一从站断电或失联自动触发全网跨板切力矩锁存；主站停跳双轴各自超时进 `0x0C` 锁存，主站冷重启 **6 ms** 内同步全网锁存且 2 s 不自启，必须完成解除急停与复位两步指令才可回到 `IDLE`。
- **端到端台架自动化取证**：上位机自动化脚本驱动 100 轮高负载急停循环，结合 12 MS/s 逻辑分析仪直采统计分位数与 399 万拍全 ISR 脉宽，并交叉验证 `F405`（CAN 中断优先级 0）比 `G431`（优先级 3，让位于 20 kHz FOC 中断）平均快约 9 µs 的物理预期。

## 系统架构、总线仲裁与安全状态机

### 系统分层与安全联锁架构

![can-motion-hub 多轴运动控制主站与跨节点安全联锁架构](docs/assets/can_system_architecture.svg)

### 物理拓扑与 11-bit CAN 硬件仲裁优先级

![三板异构多轴 CAN 500 kbps 物理拓扑与 11-bit 硬件仲裁优先级](docs/assets/01_can_3board_topology.png)

### 三板共用精简 CiA 402 六态机与分级复位门禁

![三板共用精简 CiA 402 六态机与单向故障锁存门禁](docs/assets/04_cia402_safety_state_machine.png)

## 三维硬件拓扑与装配评审（在线交互）

> 以下视图为桌面拓扑、五端子并线与同轴装配评审模型（单文件 Three.js，支持旋转、拆解与单板特写），用于布线与方案核对，不替代台架实测结论。

- **在线 3D 交互打开**：[三板 CAN 联调与同轴装配三维评审](https://liucoder317.github.io/demos/can-3board-review.html)

[![三板 CAN 联调与同轴装配桌面总览](docs/assets/can-3board-review-preview.png)](https://liucoder317.github.io/demos/can-3board-review.html)

## 硬件拓扑、目录结构与本地验证

<details>
<summary>节点硬件配置、目录结构与电气冒烟基线（点击展开）</summary>

| 节点 | 主控与外设 | 角色与终端配置 |
| --- | --- | --- |
| `master-g0b1/` | `STM32G0B1CBT6`（64 MHz、FreeRTOS、`TIM14` 时基、`FDCAN1` TX Queue + `TJA1051T/3`） | 多轴主站调度与急停抢占（中间节点，拔除 `120 Ω`） |
| `slave-f405/` | `STM32F405RGT6`（`TMC2209 + MT6701`、板载隔离 `B0505S + CA-IS3742 + TJA1050`） | 闭环步进从站与限位 / `ENN` 切力矩（右端节点，保留 `120 Ω`） |
| `foc-joint-servo` | `STM32G431CBU6`（170 MHz、20 kHz FOC、`SIT1050T` 经典 CAN） | 旋转关节伺服从站（左端节点，保留板载 `120 Ω`） |
| `PCAN-USB` 旁路 | PCAN 兼容 USB-CAN（500 kbps，支路 `< 15 cm`） | 75～80% 背景填充帧注入与抓包统计（拔除 `120 Ω`） |

- **电气前置基线**：三板并线断电整线 `60.5 Ω`；`F405` 单板隔离断电测得 `OL`、`B0505S = 5.22 V`、复位 `ENN = 3.3 V`；拔除单端 `120 Ω` 短线容错零错帧；双板 Keil ARMCC V5.06 编译均 `0E / 0W`（`slave-f405` `RW_IRAM2 = 0`，四级嵌套栈 `1,568 ≤ 2,457 B`）。

```text
can-motion-hub/
├── common/can_proto/   # 共享纯 C 经典 CAN 编解码与精简六态机（与 foc-joint-servo 逐字节同步）
├── master-g0b1/        # STM32G0B1CBT6 FreeRTOS 多轴主站工程（CubeMX + Keil MDK）
├── slave-f405/         # STM32F405RGT6 闭环步进从站工程（CubeMX + Keil MDK，独立实现）
├── docs/               # 协议规范、架构/实测图件与三板台架验收日志
├── tests/              # 主机端纯 C 单元测试、回归脚本与检查入口
└── tools/              # 仓库分层/卫生检查、双轴急停压测与逻辑分析仪 CSV 统计脚本
```

</details>

<details>
<summary>主机自动化验证与局部调试命令（点击展开）</summary>

在仓库根目录执行完整主机回归：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1
```

日常局部调试支持 `-List` 查看分组、`-Suite test_stepper_motion` 指定套件或 `-Module master|slave|can` 按模块运行（结果标为 `PARTIAL`）；静态与分层检查可运行 `python -B tools/check_repo.py --module slave`。修改安全联锁、共享协议或交付前请执行无参数全量回归。

</details>

## 协议口径与已知边界

- **轻量协议口径**：11-bit CAN ID 参照 CANopen 习惯分配（`0x000` 急停、`0x08x` EMCY、`0x18x` TPDO、`0x20x/0x211` 控制与预留力矩、`0x30x` 管理、`0x40x` 位置、`0x700` 心跳），运行轻量级二进制精简六态机，不运行完整 CiA 301/402 协议栈，详见 [can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md)。
- **安全与隔离边界**：总线 `0x000` 急停属于**功能级停机**（不宣称具备 SIL/PL STO 等级），实测按“主站入槽 → 从站切力矩（`MOE=0` / `ENN↑`）”严格上界统计；三板联调共用 24 V 分线器测得 `G0B1 ↔ F405` 地间 `1.3 Ω`，按“板载隔离芯片、联调共参考地台架”口径记录；`F405` 为配置 A 原厂无 `PB13` 硬限位回读飞线。
- **后续深化项**：受控 Bus-Off 物理短接注入延后至具备专用限能夹具后再测；`≥ 1000` 轮长尾分布与外置相电流/机械停稳第 5 层统计归入后续深化项。

## 许可证

本项目采用 [MIT License](LICENSE) 开源；ST HAL / CMSIS / FreeRTOS 第三方代码保留各自原许可证头。
