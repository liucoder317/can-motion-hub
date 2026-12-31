# can-motion-hub · 异构多轴 CAN 运动控制与安全联锁中枢

[![Host CI](https://github.com/liucoder317/can-motion-hub/actions/workflows/ci.yml/badge.svg)](https://github.com/liucoder317/can-motion-hub/actions/workflows/ci.yml)

> [!IMPORTANT]
> **产品定位**：面向具身机器人“旋转关节 + 直线滑台”多轴协同，基于 **`FreeRTOS`** 与 **`Classic CAN 500 kbps`** 搭建一主两从三板异构组网（`STM32G0B1` 主站统一编排 `G431` FOC 旋转伺服与 `F405` 隔离闭环步进滑台），聚焦多任务确定性调度、高负载硬抢占急停与跨节点故障互锁。
>
> 🔗 **配套旋转关节仓**：[foc-joint-servo](https://github.com/liucoder317/foc-joint-servo)（逐字节共用 `common/can_proto/`） · **在线交互**：[三板 3D 拓扑评审](https://liucoder317.github.io/demos/can-3board-review.html) · **协议与日志**：[共享 CAN 协议 v1](docs/can_bus_protocol_v1.md) · [三板完整台架日志](docs/test-log.md)

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/can_kpi_v2_dark.svg">
    <img alt="can-motion-hub 核心三板联调指标" src="docs/assets/can_kpi_v2_light.svg" width="100%">
  </picture>
</p>

### 三板真机联动与 0x000 急停安全锁存实拍

![三板异构多轴 CAN 真机联动与急停撤力矩锁存实拍预览](docs/assets/can_3board_demo_preview.gif)

<sub>实拍展示：G0B1 主站调度 F405 隔离步进滑台与 G431 旋转 FOC 关节联动，抬臂约 93° 保持后下发 `0x000` 急停瞬间撤力矩垂落锁存，未解除急停拒收 `reset`，两步解锁回 `IDLE`（演示固件为 M2 冻结版 + G431 M3 标定兼容版，仅作功能与安全门禁直观演示，不替代下方 M2 100 轮 75～80% 负载严格时延实测）。</sub>

![三板 75～80% 负载 100 轮双轴急停切力矩延迟分布、G431 399 万拍全 ISR 预算与三板栈水位](docs/assets/03_estop_and_isr_benchmarks.png)

---

## 核心工程能力与方案决策

### 1. FreeRTOS 确定性多任务调度与 FDCAN 急停抢占队列

<img src="docs/assets/badge-arch.svg" alt="架构规划" height="19" valign="middle"> `STM32G0B1` 主站采用 **`FreeRTOS 确定性三任务架构`**（安全仲裁、5 ms 双轴周期调度、串口遥测），按最迟响应截止期分配优先级，避免低速串口日志拖累控制与安全链路；双仓逐字节复用零 HAL 共享 CAN 协议与精简六态机。

<img src="docs/assets/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 针对高总线负载下普通控制帧挤占安全通道的问题，启用 **`FDCAN TX Queue`** 为最高优先级 `0x000` 急停广播预留专用发送槽，确保急停帧在任意总线拥塞下只需等待最多 1 帧在途报文即可立即赢得硬件仲裁。

<img src="docs/assets/badge-res.svg" alt="量化验收" height="19" valign="middle"> 高负载联调下三任务栈峰值稳压在 **25% / 36% / 41%（0 抖动 0 溢出）**；稳态留存 **39 万帧 0 错 0 丢**长稳实测，75～80% 总线负载下 **100/100 轮双轴切力矩均 ≤ 0.400 ms**（距 1.0 ms 门限留出 **2.5×** 安全余量）。

---

### 2. 中断临界区并发安全与防 ABA 故障锁存状态机

<img src="docs/assets/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 针对 `Cortex-M0+` 无 `BASEPRI` 寄存器的硬件约束，设计极短关中断临界区，将**单调故障代次 `fault_gen`** 与总线发送槽校验绑定为原子操作，防止多字段状态更新撕裂。

<img src="docs/assets/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 堵死“清故障瞬间并发到达的旧使能指令覆盖安全锁存态”的 **ABA 误启动漏洞**；急停恢复严格执行**两步防误解锁**（未解除急停电平前直接拒收复位指令，解除后仍保持锁存态，再发复位才允许回安全待机态 `IDLE`）。

<img src="docs/assets/badge-res.svg" alt="量化验收" height="19" valign="middle"> 并发与乱序边界全覆盖主机单测与实板验证；**主站运行态掉电冷重启 6 ms 内自动同步从站锁存态**，静置 2 s 双轴绝不自启，全程拒复/误启 **0 次**。

![三板共用精简 CiA 402 六态机与单向故障锁存门禁](docs/assets/04_cia402_safety_state_machine.png)

---

### 3. 闭环步进从站零 HAL 重构与质量验证门禁

<img src="docs/assets/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 在 `STM32F405` 步进从站上落地**零 HAL 核心分层重构**（控制规划、状态机与协议脱离芯片外设），实现安全总闸、光电复触回零、双层看门狗与分级堵转保护（告警不停机 → 超限封波并清回零标志）。

<img src="docs/assets/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 采用剩余行程分级减速抑制过冲，结合原理图核对硬件限位切断驱动使能路径；全仓建立主机单元测试、CubeMX 生成区保护、头文件自包含编译、链接负例与静态代码扫描自动化门禁。

<img src="docs/assets/badge-res.svg" alt="量化验收" height="19" valign="middle"> 实板验证**复触回零 0 误差**、**1000～5000 Hz 往返闭环误差 ±1～2 步**、堵转超 200 步瞬时封波锁存；全仓 **9 套主机单测**、**Cppcheck 零告警**与**双板 Keil 编译 0 Error / 0 Warning** 全绿。

---

### 4. 三板异构组网联调与跨节点安全联锁压测

<img src="docs/assets/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 完成 **`G0B1 主站 + G431 旋转 FOC + F405 隔离 CAN 步进`** 三板手拉手组网，并用 PCAN-USB 旁路注入 75～80% 背景填充帧，配合 **12 MS/s 逻辑分析仪**与自动化脚本端到端统计双轴切力矩延迟分布。

<img src="docs/assets/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 现场定位并解决从站线序反接（同步实证 201 ms Bus-Off 自动恢复）及上位机同 ID 冲突；系统注入**单节点断电离线、活动态失联、主站停跳与单端拔终端**等跨板异常场景，验证全网双向互锁。

<img src="docs/assets/badge-res.svg" alt="量化验收" height="19" valign="middle"> 100/100 轮双轴急停实测 **G431 max 400.2 µs / F405 max 380.2 µs**（与两板 CAN 中断优先级差吻合），同期测得 G431 **399 万拍全 ISR 峰值 28.08 µs（0 超时）**；60 s 静默与 **610 fps** 双轴同步联动全程 **0 错帧、0 丢帧**。

![三板异构多轴 CAN 500 kbps 物理拓扑与 11-bit 硬件仲裁优先级](docs/assets/01_can_3board_topology.png)

![三板异构多轴 CAN 500 kbps 实拍硬件台架（左：42EM64 + G431 FOC；中：直线步进滑台；右：F405 隔离从站 + G0B1 主站）](docs/assets/can_3board_bench_real_1080p.jpg)

---

## 台架实测总览表（三板联调）

| 验证维度 | 核心实测结果 | 测试工况与口径 | 证据 |
| --- | --- | --- | --- |
| 高负载双轴急停 | G431 **max 400.2 µs** · F405 **max 380.2 µs** | 75～80% 负载 100/100 轮（≤ 1.0 ms），12 MS/s 直采，0 超标 0 错帧 | [实测图](docs/assets/03_estop_and_isr_benchmarks.png) · [日志](docs/test-log.md) |
| 并发全 ISR 预算 | 399 万拍 **max 28.08 µs**（P95 11.25 µs） | 高负载联调期间同步采 G431 全 ISR（< 50 µs），0 overrun | [实测图](docs/assets/03_estop_and_isr_benchmarks.png) · [日志](docs/test-log.md) |
| 跨节点故障互锁 | 断电/失联双向锁存 · 冷重启 **6 ms** 同步锁 | 主站停跳双轴独立 300 ms 锁存，重上电 2 s 不自启，须两步解锁 | [状态机图](docs/assets/04_cia402_safety_state_machine.png) · [日志](docs/test-log.md) |
| 三板联动与栈水位 | 60 s 静默 0 错帧 · **610 fps** 双轴同步定位 | G431 0.011 rad / F405 30.01→9.99 mm；主站任务栈 25% / 36% / 41% | [真机 GIF](docs/assets/can_3board_demo_preview.gif) · [台架实拍](docs/assets/can_3board_bench_real_1080p.jpg) |
| 闭环步进从站 | 复触回零 **err = 0 step** · 闭环 **±1～2 step** | 1000～5000 Hz 往返；堵转超 200 步封波锁存并清回零标志 | [日志](docs/test-log.md) |
| 工程门禁与编译 | **9 套**主机 C 单测 · Cppcheck **0 告警** | 双板 Keil 均 **0E / 0W**；54 项链接负例与 16 头文件自包含全过 | [日志](docs/test-log.md) |

---

## 系统架构与 3D 装配评审

![can-motion-hub 多轴运动控制主站与跨节点安全联锁架构](docs/assets/can_system_architecture.svg)

> [!TIP]
> **在线 3D 硬件拓扑与装配评审**（单文件 Three.js，支持旋转、拆解与单板特写，用于布线核对，不替代台架实测结论）：
> [在线打开三板 CAN 联调三维评审](https://liucoder317.github.io/demos/can-3board-review.html)

[![三板 CAN 联调与同轴装配桌面总览](docs/assets/can-3board-review-preview.png)](https://liucoder317.github.io/demos/can-3board-review.html)

---

## 硬件拓扑、目录结构与本地验证

<details>
<summary>节点硬件配置、目录结构与电气冒烟基线（点击展开）</summary>

| 节点 | 主控与外设 | 角色与终端配置 |
| --- | --- | --- |
| `master-g0b1/` | `STM32G0B1CBT6`（64 MHz、FreeRTOS、FDCAN1 TX Queue + TJA1051T/3） | 多轴主站调度与急停抢占（中间节点，拔除 120 Ω） |
| `slave-f405/` | `STM32F405RGT6`（TMC2209 + MT6701、板载隔离 CAN） | 闭环步进从站与限位 / 切力矩（右端节点，保留 120 Ω） |
| `foc-joint-servo` | `STM32G431CBU6`（170 MHz、20 kHz FOC、经典 CAN） | 旋转关节伺服从站（左端节点，保留 120 Ω） |
| `PCAN-USB` 旁路 | PCAN 兼容 USB-CAN（500 kbps，短支路） | 75～80% 背景填充帧注入与抓包统计（拔除 120 Ω） |

- **电气前置基线**：三板并线断电整线 `60.5 Ω`；`F405` 单板隔离断电测得 `OL`、隔离电源 `5.22 V`、复位安全封波 `3.3 V`；拔除单端 `120 Ω` 短线容错零错帧；双板 Keil 编译 `0E / 0W`（`slave-f405` 四级嵌套栈 `1,568 ≤ 2,457 B`）。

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

```powershell
# 全量主机回归（9 套 C 单测 + 生成区/头文件/分层/Cppcheck 门禁）
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1
```

日常局部调试支持 `-List`、`-Suite test_stepper_motion` 或 `-Module master|slave|can`（结果标 `PARTIAL`）；修改安全联锁、共享协议或交付前请执行无参数全量回归。

</details>

## 协议口径与安全边界

> [!NOTE]
> - **轻量协议口径**：11-bit CAN ID 参照 CANopen 习惯分配，运行轻量级二进制精简六态机（非完整 CiA 301/402 协议栈），详见 [can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md)。
> - **安全与隔离口径**：总线 `0x000` 急停属于**功能级停机**（非 SIL/PL STO），延迟按“主站入槽 → 从站切力矩”严格上界统计；三板共用 24 V 分线器联调实测地间 `1.3 Ω`，按“板载隔离芯片、联调共参考地台架”记录；`F405` 为原厂配置 A（无硬限位回读飞线）。
> - **后续深化项**：受控 Bus-Off 物理短接注入延后至具备专用限能夹具后再测；≥ 1000 轮长尾分布与外置相电流/机械停稳统计归入后续深化项。

## 许可证

本项目采用 [MIT License](LICENSE) 开源；ST HAL / CMSIS / FreeRTOS 第三方代码保留各自原许可证头。
