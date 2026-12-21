# Classic CAN 500 kbps 统一运动控制协议与三板联调规范（v1.1）

本文档作为「`STM32G0B1`（FreeRTOS 主站）+ `STM32G431`（FOC 旋转关节从站）+ `STM32F405`（闭环步进直线从站）+ `PCAN-USB`」三板异构多轴系统的**单一事实源（Single Source of Truth）**，统一固化硬件物理层基线、CAN ID 仲裁分配、精简 CiA 402 状态机、统一故障码表、8 字节紧凑帧布局、分级急停延迟口径与联调验收顺序。

---

## 1. 硬件基线与物理层约束

> **实现范围**　[共享协议库](../common/can_proto/motion_can_proto.h)与 `G431` 经典 CAN 500 kbps 驱动（`bsp_can` / `servo_can`）已接入目标工程，并已完成 `G431` 单位置闭环（`0x401` / `0x301` / `0x000` / `0x700` / `0x181` / `0x081`）主机单测与 24 V 裸轴全项验收（详见 `foc-joint-servo` 仓库 `docs/test-log.md`）。
>
> **版本边界（v1.1 兼容 v1.0）**　单位置控制独立使用 `0x401`（版本字 `0x10`，小端序，8-bit 递增滚码）。`0x201`（旧版电流域 MIT 64-bit 紧凑帧）保留原定义与编解码但运行时默认不开放，**严禁在原 ID 上静默更换物理单位**；后续力矩域 MIT 控制独立分配新帧 **`0x211`**，并预留单分区在线升级（`0x500+id / 0x520+id / 0x540+id`）与可选电源安全监控节点（`node_id = 0x03`，`0x083 / 0x183`）。`0x000 SAFE_DISABLE (cmd=2)` 除在运行态安全封波外，亦作为外部急停请求电平的解除信号，但绝不清除已进入的 `FAULT_LATCHED` 锁存态（仍须显式 `0x301 CMD_FAULT_RESET`）。

- **全链路物理层**：仅支持 Classic CAN 2.0（11-bit 标准帧），标称波特率 **500 kbps**，单帧最大 **8 字节**（无 CAN-FD / 无 EtherCAT）。
- **三板位时序与发送模式（已核实对齐）**：
  - `STM32G431`（170 MHz，`PA11 = FDCAN1_RX / PA12 = FDCAN1_TX`，`AF9`）：`ClockDivider = DIV1, NominalPrescaler = 17, NominalTimeSeg1 = 16, NominalTimeSeg2 = 3, SJW = 1`（`20 TQ`，采样点 **85.0%**）；`FDCAN1_IT0_IRQn` 抢占优先级固定为 **3**（严格低于 `TIM1_BRK = 0` 与 `ADC1_2 = 1`）；已配置为 `FDCAN_TX_QUEUE_OPERATION (TFQM = 1)` 按 CAN ID 优先级仲裁（历史单板初版基线为 `TX_FIFO`）；收发器 `U5` 需 24 V 主电提供 `+5V` 才能通信，`S` 脚直接接地。
  - `STM32G0B1`（HSE 8 MHz → PLL/SYSCLK/FDCAN 64 MHz，`FDCAN1`，`PB8 = RX / PB9 = TX`，FreeRTOS 主站）：`PSC = 8, Seg1 = 13, Seg2 = 2, SJW = 1`（`16 TQ`，采样点 **87.5%**），已配置 `FDCAN_TX_QUEUE_OPERATION (TFQM = 1)`。
  - `STM32F405`（HSE 8 MHz → APB1 42 MHz，`CAN1`，`PA11 = RX / PA12 = TX`，板载隔离 CAN）：`PSC = 6, BS1 = 11, BS2 = 2, SJW = 1`（`14 TQ`，采样点 **85.7%**）。
- **四节点拓扑与终端电阻（免飞线、免拆焊，断电整线阻值 ≈ 60 Ω）**：
  - 物理手拉手顺序：
    `G431 (H17, R15 120 Ω 焊死保留) ── G0B1 (CN3, 拔 H2) ── PCAN-USB (拔 120R, 短分支 < 15 cm) ── F405 (CN10, 保留 H7 120 Ω)`
  - 端子线序（按信号名连接，严禁机械直连）：
    - `G431 H17`：`1 = AGND`、`7 = CANH`、`8 = CANL`
    - `G0B1 CN3`：`1 = GND`、`2 = CANL`、`3 = CANH`
    - `F405 CN10`：`1 = MESS_GND`、`2 = CANH`、`3 = CANL`（与 `CN3` 的 2/3 脚相反，须交叉连接）
- **供电与隔离安全（四级测地实证口径）**：
  - 采用双独立 24 V 电源：`XY-SK80H` 单供 `G431`；另一只 24 V 适配器供 `F405 + G0B1`。联调取证时全系统仅保留一路非隔离 USB 连接，严防多路调试器/USB-CAN 经 PC 形成地环路。
  - 联调时拔掉 `F405` 非隔离调试口（`U10`），上电复测 `F405` 隔离电源 `B0505S-1WR3` 空载/轻载输出电压（若超 `TJA1050` 上限 `5.25 V` 则并接假负载拉回 `4.75～5.25 V`）。
  - **隔离边界如实核查**：当 `F405` 与 `G0B1` 共用电源负极且 `G0B1` 非隔离 CAN 地接入参考地时，外部地线可能旁路 `F405` 板内隔离屏障。联调前须分四级记录 `F405 MESS_GND` 对功率地 `GND` 通断（① 单板断开线束、② 接入共用电源、③ 接入 CAN 参考地、④ 接入 PC/调试器）；若存在外部共地通路，测试报告如实标注为“板载隔离收发器、系统共参考地台架”，不宣称整机完整电气隔离。
  - 禁止带电插拔 DC 电源头，统一由上游电源总开关控电。

---

## 2. CAN ID 仲裁规划与带宽预算

### 2.1 节点编号（`node_id`）

| `node_id` | 角色 | 硬件平台 |
|---:|---|---|
| `0x00` | 全网广播 / 主站 | `STM32G0B1`（FreeRTOS） |
| `0x01` | FOC 旋转关节从站 | `STM32G431`（裸机 20 kHz） |
| `0x02` | 闭环步进直线从站 | `STM32F405`（裸机闭环） |
| `0x03` | 电源/电池安全监控节点（预留） | 独立低压 BMS 台架（可选扩展） |

### 2.2 11-bit 标准帧 ID 分配（低 ID 高仲裁优先级）

> 按 CANopen 习惯划分 11-bit ID 区间，但运行轻量二进制状态机，不运行完整 CiA 301/402 对象字典协议栈。

| CAN ID | 方向 | 触发周期 | DLC | 帧类型与用途 |
|---|---|---|---:|---|
| `0x000` | `G0B1 → All` | 事件触发 | `2` | 全网急停广播 / 统一安全封波（最高仲裁优先级） |
| `0x081` | `G431 → G0B1` | 事件触发 | `4` | `G431` EMCY 故障抢占帧 |
| `0x082` | `F405 → G0B1` | 事件触发 | `4` | `F405` EMCY 故障抢占帧 |
| `0x083` | `Node3 → G0B1` | 事件触发 | `4` | 预留电源/BMS EMCY 故障抢占帧 |
| `0x181` | `G431 → G0B1` | `200 Hz` | `8` | `G431` TPDO1 实时反馈帧 |
| `0x182` | `F405 → G0B1` | `100 Hz` | `8` | `F405` TPDO1 实时反馈帧 |
| `0x183` | `Node3 → G0B1` | `10~50 Hz` | `8` | 预留电源/BMS TPDO1 状态上报帧 |
| `0x201` | `G0B1 → G431` | 保留兼容 | `8` | `G431` 旧版电流域 MIT 64-bit 紧凑帧（默认不开放，防单位冲突） |
| `0x202` | `G0B1 → F405` | `100 Hz` | `8` | `F405` RPDO1 实时控制帧 |
| `0x211` | `G0B1 → G431` | 预留力控 | `8` | `G431` 新版**力矩域** MIT 64-bit 紧凑帧（与 `0x401` 互斥，仅在 `IDLE` 切模式） |
| `0x301` | `G0B1 → G431` | 事件触发 | `8` | `G431` 精简 CiA 402 状态机与管理帧 |
| `0x302` | `G0B1 → F405` | 事件触发 | `8` | `F405` 精简 CiA 402 状态机与管理帧 |
| `0x401` | `G0B1 → G431` | `200 Hz` | `8` | `G431` RPDO2 单位置控制帧（版本 `0x10`，小端序多圈 `mrad`） |
| `0x500 + id` | `Host → Node` | 事件触发 | `≤ 8` | 预留单分区 CAN 在线升级（IAP）管理请求帧（与运动控制严格互斥） |
| `0x520 + id` | `Host → Node` | 事件触发 | `≤ 8` | 预留单分区 CAN 在线升级（IAP）数据分片帧 |
| `0x540 + id` | `Node → Host` | 事件触发 | `≤ 8` | 预留单分区 CAN 在线升级（IAP）应答与状态帧 |
| `0x700` | `G0B1 → All` | `10 Hz` | `2` | 主站 Heartbeat 保活帧 |

### 2.3 总线带宽与高负载压测分工

- **常规双轴基线流量**：`G431` `200 Hz` 双向 + `F405` `100 Hz` 双向 + `0x700` `10 Hz` = **`610 fps`**。按 Classic CAN 500 kbps、8 字节数据帧 `111～135 bit`（`222～270 µs`）估算，基线负载约 **`13.5%～16.5%`**。
- **高负载压测工况（`70%～80%` 真实总线负载）**：约 **`2600～3600 fps`**（取决于帧长与位填充）。**压测背景填充帧注入、全量 CAN 抓包与离线延迟分布统计统一由 `PCAN-USB` + PC 承担**；`G0B1` 主站（64 MHz Cortex-M0+，USART1 115200 吞吐约 `11.5 KB/s`）专注双轴周期调度、心跳/超时联锁、急停广播与本地抖动统计，不承担高负载注流与串口全量日志。

---

## 3. 统一精简 CiA 402 状态机（三板共用）

### 3.1 状态编码（`uint8_t state`，占用低 4 bit）

| 编码 | 枚举名 | 含义 | 允许响应该节点 `RPDO1`？ | 功率输出状态 |
|---:|---|---|---|---|
| `0` | `MOTION_CAN_STATE_INIT` | 上电自检 / 零偏校准 | 否 | 强制封波 |
| `1` | `MOTION_CAN_STATE_IDLE` | 上电默认安全封波待机 | 否 | 强制封波 |
| `2` | `MOTION_CAN_STATE_HOMING` | `F405` 光电回零 / `G431` 电角度对齐 | 否 | 仅内部受控对齐/回零 |
| `3` | `MOTION_CAN_STATE_OP_ENABLED` | 使能运行 | **是** | 闭环运行 |
| `4` | `MOTION_CAN_STATE_QUICK_STOP` | 受控快停（停稳后自动落回 `IDLE`） | 否 | 仅内部受控减速停机 |
| `5` | `MOTION_CAN_STATE_FAULT_LATCHED` | 单向故障锁存 | 否 | 强制封波，**严禁自动恢复** |

### 3.2 状态跃迁硬规则

1. **合法跃迁**：
   - `INIT → IDLE`：本地上电校准与硬件自检通过（`OnInitComplete`）。
   - `IDLE → OP_ENABLED`：收到 `CMD_ENABLE (1)`。
   - `IDLE → HOMING`：收到 `CMD_HOMING (5)`。
   - `IDLE → IDLE`：收到 `CMD_SET_MODE (6)` 修改 `sub_mode`（仅允许在 `IDLE` 切换模式）。
   - `HOMING → IDLE`：回零/电角度对齐完成（`OnHomingDone`），或收到 `CMD_DISABLE (2)` / `SAFE_DISABLE`。
   - `OP_ENABLED / HOMING → QUICK_STOP`：收到 `CMD_QUICK_STOP (3)`。
   - `QUICK_STOP → IDLE`：停稳完成（`OnQuickStopDone`），或收到 `CMD_DISABLE (2)` / `SAFE_DISABLE`。
   - `OP_ENABLED → IDLE`：收到 `CMD_DISABLE (2)` 或广播 `0x000 SAFE_DISABLE (2)`。
   - **任意状态 → `FAULT_LATCHED`**：触发任一 `severity = 2 (FATAL_LATCH)` 故障，或收到广播 `0x000 ESTOP_LATCH (1)`。
   - **`FAULT_LATCHED → IDLE`（唯一退出路径）**：物理故障条件已消除（`fault_condition_present == false`）**且**显式收到 `CMD_FAULT_RESET (4)`；复位后只回到封波态 `IDLE`，必须再收 `CMD_ENABLE (1)` 才能运行。
2. **禁止项（单向锁存防绕过）**：
   - 严禁故障消除后自动退出 `FAULT_LATCHED`。
   - `FAULT_LATCHED` 下严禁响应 `CMD_ENABLE`、`CMD_DISABLE`、`CMD_HOMING`、`CMD_QUICK_STOP`、`CMD_SET_MODE` 或 `SAFE_DISABLE` 降级到 `IDLE`。
   - 故障发生时保留首次根因故障 `first_fault`（First-Fault Preservation），仅在合法 `CMD_FAULT_RESET` 成功退回 `IDLE` 时清除。

---

## 4. 统一故障码表（三板共用 `uint8_t fault_code`）

### 4.1 严重等级定义（`uint8_t severity`）

| `severity` | 枚举名 | 行为语义 |
|---:|---|---|
| `0` | `MOTION_CAN_SEV_NONE` | 无故障 |
| `1` | `MOTION_CAN_SEV_WARN` | **告警不封波**：发 EMCY 上报主站，状态机保持当前运行态，不触发锁存 |
| `2` | `MOTION_CAN_SEV_FATAL_LATCH` | **致命锁存封波**：立即硬/软封波，单向锁存进入 `STATE_FAULT_LATCHED`，发 EMCY 抢占上报主站 |

### 4.2 统一故障码枚举（`uint8_t fault_code`）

| `fault_code` | 枚举名 | `severity` | 含义与触发条件 | 适用节点与本地映射 |
|---:|---|---:|---|---|
| `0x00` | `MOTION_CAN_FAULT_NONE` | `0` (`NONE`) | 无故障 | 全网；`G431: SERVO_FAULT_NONE` |
| `0x01` | `MOTION_CAN_FAULT_OCP_HW` | `2` (`FATAL_LATCH`) | 硬件过流 Break（`COMP1 + DAC3 → TIM1_BKIN`） | `G431`；映射 `SERVO_FAULT_OCP_HW` |
| `0x02` | `MOTION_CAN_FAULT_OCP_SW` | `2` (`FATAL_LATCH`) | 三相软件过流（20 kHz 连续超限） | `G431`；映射 `SERVO_FAULT_OCP_SW` |
| `0x03` | `MOTION_CAN_FAULT_VBUS_OVP` | `2` (`FATAL_LATCH`) | 母线过压（`> 32.0 V` 消抖触发） | `G431`；映射 `SERVO_FAULT_OVP` |
| `0x04` | `MOTION_CAN_FAULT_VBUS_UVP` | `2` (`FATAL_LATCH`) | 母线欠压（`< 18.0 V` 消抖触发） | `G431`；映射 `SERVO_FAULT_UVP` |
| `0x05` | `MOTION_CAN_FAULT_ADC_STALL` | `2` (`FATAL_LATCH`) | 20 kHz ADC 注入采样停摆（`> 5 ms`） | `G431`；映射 `SERVO_FAULT_ADC_ERR` |
| `0x06` | `MOTION_CAN_FAULT_CALIB_INIT` | `2` (`FATAL_LATCH`) | 上电零偏校准越界/超时，或模拟前端/PWM 启动失败 | `G431`；映射 `SERVO_FAULT_CALIB_FAIL \| INIT_FAIL` |
| `0x07` | `MOTION_CAN_FAULT_ENCODER_ERR` | `2` (`FATAL_LATCH`) | 编码器通信/信号异常（KTH7823 SPI/ABZ 或 MT6701 异常） | `G431`、`F405` |
| `0x08` | `MOTION_CAN_FAULT_HARD_LIMIT` | `2` (`FATAL_LATCH`) | 机械硬限位开关触发（`ANY_HARD_STOP#` 拉低） | `F405` |
| `0x09` | `MOTION_CAN_FAULT_STEP_LOSS_WARN` | `1` (`WARN`) | 步进丢步告警（编码器偏差 `> 20` 步，继续运行并上报） | `F405` |
| `0x0A` | `MOTION_CAN_FAULT_STEP_LOSS_FATAL` | `2` (`FATAL_LATCH`) | 步进严重丢步急停（编码器偏差 `> 200` 步，立即锁存停机） | `F405` |
| `0x0B` | `MOTION_CAN_FAULT_HOMING_TIMEOUT` | `2` (`FATAL_LATCH`) | 光电回零或电角度对齐超时 | `F405`、`G431` |
| `0x0C` | `MOTION_CAN_FAULT_CAN_WDG_TIMEOUT` | `2` (`FATAL_LATCH`) | CAN 看门狗超时（从站 `> 300 ms` 无保活/控制，主站 `> 50 ms` 丢反馈） | 全网 |
| `0x0D` | `MOTION_CAN_FAULT_ESTOP_BROADCAST` | `2` (`FATAL_LATCH`) | 收到主站 `0x000` 全网急停广播（`cmd = 1`），强制锁存封波 | 全网 |
| `0x0E` | `MOTION_CAN_FAULT_CAN_BUS_OFF` | `2` (`FATAL_LATCH`) | CAN 控制器发生 Bus-Off 离线故障（硬件恢复后维持锁存） | 全网 |
| `0x0F` | `MOTION_CAN_FAULT_OVERSPEED` | `2` (`FATAL_LATCH`) | 机械转速连续超限 | `G431`；映射 `SERVO_FAULT_OVERSPEED` |
| `0xFF` | `MOTION_CAN_FAULT_INTERNAL` | `2` (`FATAL_LATCH`) | 未分类内部固件断言/异常故障（含 `G431` 快停超时、FIFO0 丢帧，通过 `aux_val` 区分原始故障位） | 全网 |

---

## 5. 8 字节紧凑帧布局

> **字节序总约定**：除 `0x201` MIT 64-bit 位打包采用**大端位序（MSB 在前）**外，其余所有多字节整数（`uint16_t` / `int16_t` / `uint32_t`）均采用**小端序（Little-Endian）**，且代码中严格使用显式字节移位编解码（禁止结构体内存强转）。

### 5.1 `0x000`：全网急停广播（`G0B1 → All`，DLC = `2`）

| 字节 | 字段 | 类型 | 说明 |
|---|---|---|---|
| `B0` | `cmd` | `uint8_t` | `1` = 全网急停锁存（`ESTOP_LATCH`）；`2` = 全网安全封波（`SAFE_DISABLE`） |
| `B1` | `src_node` | `uint8_t` | 触发源节点号（`0x00` 主站 / `0x01` G431 / `0x02` F405） |

### 5.2 `0x081 / 0x082`：EMCY 故障抢占帧（`Slave → G0B1`，DLC = `4`）

| 字节 | 字段 | 类型 | 说明 |
|---|---|---|---|
| `B0` | `fault_code` | `uint8_t` | 统一故障码（见第 4.2 节） |
| `B1` | `severity` | `uint8_t` | `1` = 告警不封波；`2` = 致命锁存封波（须与故障码默认严重等级匹配） |
| `B2..B3` | `aux_val` | `uint16_t` (LE) | 故障现场辅助值（如母线电压 mV、步数偏差绝对值、原始故障掩码等） |

### 5.3 `0x201`：FOC 旧版电流域 MIT 64-bit 紧凑控制帧（保留兼容，默认不开放，DLC = `8`）

| 字段 | 位宽 | 物理范围 | 单位 | 理论分辨率 / 最大量化误差 |
|---|---:|---|---|---|
| `p_des` | `16 bit` (`0..65535`) | `[-12.5, +12.5]` | `rad` | `0.0003815` / `≤ 0.000191 rad` |
| `v_des` | `12 bit` (`0..4095`) | `[-45.0, +45.0]` | `rad/s` | `0.02198` / `≤ 0.0110 rad/s` |
| `kp` | `12 bit` (`0..4095`) | `[0.0, 10.0]` | `A/rad` (或等效刚度) | `0.002442` / `≤ 0.00123` |
| `kd` | `12 bit` (`0..4095`) | `[0.0, 2.0]` | `A·s/rad` (或等效阻尼) | `0.0004884` / `≤ 0.000245` |
| `iq_ff` | `12 bit` (`0..4095`) | `[-3.0, +3.0]` | `A` | `0.001465` / `≤ 0.000733 A` |

- **量化公式**（编码前强制检查有限值且在 `[min, max]` 内，越界或 `NaN/Inf` 直接拒绝返回错误）：
  $$q = \left\lfloor \frac{x - x_{\min}}{x_{\max} - x_{\min}} \cdot (2^N - 1) + 0.5 \right\rfloor, \qquad \hat{x} = \frac{q}{2^N - 1} \cdot (x_{\max} - x_{\min}) + x_{\min}$$
- **大端位打包字节布局**：
  - `B0 = p[15:8]`
  - `B1 = p[7:0]`
  - `B2 = v[11:4]`
  - `B3 = (v[3:0] << 4) | kp[11:8]`
  - `B4 = kp[7:0]`
  - `B5 = kd[11:4]`
  - `B6 = (kd[3:0] << 4) | iq[11:8]`
  - `B7 = iq[7:0]`

### 5.4 `0x181`：FOC TPDO1 实时反馈帧（`G431 → G0B1`，200 Hz，DLC = `8`）

| 字节 | 字段 | 类型 | 比例尺与说明 |
|---|---|---|---|
| `B0` | `(seq << 4) \| state` | `uint8_t` | 高 4 bit = 滚码 `seq (0..15)`；低 4 bit = `state (0..5)` |
| `B1` | `fault_code` | `uint8_t` | 当前活动故障码（无故障为 `0x00`） |
| `B2..B3` | `pos_i16` | `int16_t` (LE) | 机械位置，单位 `0.001 rad`（范围 `[-32.768, +32.767] rad`） |
| `B4..B5` | `vel_i16` | `int16_t` (LE) | 机械转速，单位 `0.01 rad/s`（范围 `[-327.68, +327.67] rad/s`） |
| `B6..B7` | `iq_i16` | `int16_t` (LE) | 实测 `Iq` 电流，单位 `0.001 A`（范围 `[-32.768, +32.767] A`） |

### 5.5 `0x202`：步进 RPDO1 实时控制帧（`G0B1 → F405`，100 Hz，DLC = `8`）

| 字节 | 字段 | 类型 | 比例尺与说明 |
|---|---|---|---|
| `B0` | `(seq << 4) \| mode` | `uint8_t` | 高 4 bit = `seq (0..15)`；低 4 bit = `mode`（`0` = 保持，`1` = 绝对定位，`2` = 回零） |
| `B1` | `flags` | `uint8_t` | `bit0` = 使能请求，`bit1` = 快停，其余 bit 保留为 `0` |
| `B2..B3` | `target_pos_u16` | `uint16_t` (LE) | 目标位置，单位 `0.01 mm`（行程 `0 ~ 240.00 mm` 即 `0 ~ 24000`） |
| `B4..B5` | `max_freq_u16` | `uint16_t` (LE) | 最大步进频率，单位 `Hz`，合法范围 `500 ~ 5000 Hz`（`mode = 0` 保持态允许填 `0` 或 `500 ~ 5000`） |
| `B6..B7` | `reserved` | `uint8_t[2]` | 保留，固定填 `0x00` |

### 5.6 `0x182`：步进 TPDO1 实时反馈帧（`F405 → G0B1`，100 Hz，DLC = `8`）

| 字节 | 字段 | 类型 | 比例尺与说明 |
|---|---|---|---|
| `B0` | `(seq << 4) \| state` | `uint8_t` | 高 4 bit = 滚码 `seq (0..15)`；低 4 bit = `state (0..5)` |
| `B1` | `fault_code` | `uint8_t` | 当前活动故障码（无故障为 `0x00`） |
| `B2..B3` | `actual_pos_u16` | `uint16_t` (LE) | 编码器实测位置，单位 `0.01 mm` |
| `B4..B5` | `step_err_i16` | `int16_t` (LE) | 指令步数与编码器步数偏差，单位 `step` |
| `B6` | `io_flags` | `uint8_t` | `bit0` = 左限位，`bit1` = 右限位，`bit2` = 已回零，`bit3` = 丢步告警 (`> 20` 步)，`bit4` = 运动中 |
| `B7` | `reserved` | `uint8_t` | 保留，固定填 `0x00` |

### 5.7 `0x301 / 0x302`：精简 CiA 402 状态机与管理帧（`G0B1 → Slave`，DLC = `8`）

| 字节 | 字段 | 类型 | 说明 |
|---|---|---|---|
| `B0` | `ctrl_cmd` | `uint8_t` | `1` = Enable，`2` = Disable，`3` = QuickStop，`4` = FaultReset，`5` = Homing/Align，`6` = SetMode |
| `B1` | `sub_mode` | `uint8_t` | 控制子模式（例如 FOC 电流/速度/位置/MIT 子模式，或步进开环/闭环子模式） |
| `B2..B5` | `param_u32` | `uint32_t` (LE) | 可选附加参数（无参数填 `0`） |
| `B6..B7` | `reserved` | `uint8_t[2]` | 保留，固定填 `0x00` |

### 5.8 `0x700`：主站 Heartbeat 保活帧（`G0B1 → All`，10 Hz，DLC = `2`）

| 字节 | 字段 | 类型 | 说明 |
|---|---|---|---|
| `B0` | `master_state` | `uint8_t` | 主站全局调度状态（使用统一状态编码 `0..5`） |
| `B1` | `seq` | `uint8_t` | 主站心跳递增滚码（`0..255`） |

### 5.9 `0x401`：FOC 单位置实时控制帧（`G0B1 → G431`，200 Hz，DLC = `8`）

| 字节 | 字段 | 类型 | 比例尺与说明 |
|---|---|---|---|
| `B0` | `seq` | `uint8_t` | 8-bit 递增滚码（`0..255` 回绕）；首帧任意，后续仅接纳 `(uint8_t)(new - last) ∈ [1, 127]`，重复（`0`）与乱序（`128..255`）拒收且不刷新超时计时器 |
| `B1` | `ver_flags` | `uint8_t` | 固定 `0x10`（版本 1，低 4 位保留清零） |
| `B2..B5` | `target_pos_mrad` | `int32_t` (LE) | 多圈机械目标位置，单位 `0.001 rad`（范围 `[-1000000, +1000000] mrad`） |
| `B6..B7` | `max_vel_crad_s` | `uint16_t` (LE) | 限速上限，单位 `0.01 rad/s`（`0` 表示采用本机默认限速，非零合法范围 `[10, 20944]`） |

> 配合 `0x301 CMD_SET_MODE (cmd=6, sub_mode=5)` 切入位置闭环后使用。`0x181` 反馈字段在宽类型转 `int16_t` 前执行显式饱和钳位（`MotionCan_SaturateI16`）。

### 5.10 预留扩展帧契约边界（`0x211` 力矩域 MIT / IAP / 电源监控）

1. **`0x211`（新版力矩域 MIT 控制帧，预留）**：
   - 与旧版电流域 `0x201` 物理 ID 隔离，规划采用力矩域单位（`p`: `±4π rad`，`v`: `±60 rad/s`，`Kp`: `0～2 N·m/rad`，`Kd`: `0～0.05 N·m·s/rad`，`τ_ff`: `±0.1 N·m`），编码前执行范围校验与 `NaN/Inf` 拒收；
   - 与 `0x401` 单位置模式严格互斥，模式切换（`sub_mode = 6`）仅允许在 `IDLE` 完成；正式启用前须同步冻结防陈旧目标重放机制（如序号位宽或会话保护）并在两仓同步补齐纯 C 编解码与黄金测试向量。
2. **`0x500 + id / 0x520 + id / 0x540 + id`（单分区 CAN IAP，预留）**：
   - 仅允许在 `IDLE` 且功率级完全封波状态下进入升级会话，与任何运动控制帧严格互斥；升级前先撤销旧应用有效性标记，镜像校验通过后最后写入元数据页，确保单 Bank Flash 断电可恢复（不变砖）。
3. **`0x083 / 0x183`（可选电源/BMS 节点 `node_id = 0x03`，预留）**：
   - 复用第 4 节 EMCY 语义与独立状态上报，仅在独立验证物理终端电阻、共地与电压窗兼容后接入。

---

## 6. 实时性与安全硬约束

1. **快环隔离**：`G431` 的 `FDCAN1_IT0_IRQHandler` 仅执行 RX FIFO0 收帧入队或置标志，**严禁在中断内执行浮点解包或直接改写 20 kHz 电流环状态**；统一在 1 ms 主循环解包并通过原子快照交接给快环。
2. **主站发送槽防阻塞**：`G0B1`（`TFQM = 1`）严禁常规周期业务占满全部 3 个硬件发送槽，须预留急停发帧能力；若需取消低优先级挂起帧，必须配合硬件取消完成确认与明确超时处理，不假定 `Abort` 调用返回即已释放发送槽。
3. **两层超时与双向看门狗**（从站毫秒门限预留 `+1 ms` 时基量化余量）：
   - **从站运动目标超时（`≥ 51 ms`）**：位置使能态连续 `≥ 51 ms` 未收到合法新序号 `0x401` 但总线心跳仍活时，进入 `QUICK_STOP` 受控减速（`|ω| < 5 rpm` 保持 `≥ 51 ms` 落回 `IDLE` 不锁存；`≥ 501 ms` 未停稳则锁存内部快停超时故障）。
   - **从站联机会话看门狗（`≥ 301 ms`）**：进入 CAN 联机会话（`can_session_active`）后，即便因运动超时退回 `IDLE` 仍保留原计时基准；连续 `≥ 301 ms` 无合法总线控制/心跳即锁存 `MOTION_CAN_FAULT_CAN_WDG_TIMEOUT (0x0C)` 进入 `STATE_FAULT_LATCHED`。未联机上电不启狗。
   - **主站看门狗（`> 50 ms`）**：主站对已处于 `STATE_OP_ENABLED` 的从站，若连续 `> 50 ms` 未收到 `TPDO1`（或滚码 `seq` 停滞不变），立刻广播 `0x000 (cmd = 1)` 全网急停锁存。
4. **全局过滤器与接收安全**：`STM32G431` 启用 `FDCAN1` 时必须显式调用 `HAL_FDCAN_ConfigGlobalFilter(..., FDCAN_REJECT, FDCAN_REJECT, ...)` 拒收无关帧；`0x000` 安全广播走独立于普通 SPSC 队列的原子槽并配全局单调顺序戳 `rx_order_seq`，消费安全事件时作废更早积压的普通控制帧；联机态硬件 `RF0L` 溢出触发安全封波锁存。
5. **急停延迟五层分离口径（功能停机，非 SIL/PL STO）**：
   - ① **主站调度延迟**：主站急停请求打点 → `0x000` SOF；
   - ② **双轴功能失能延迟（`≤ 1 ms` 核心验收口径）**：`0x000` SOF → `G431` `TIM1 MOE = 0` 封波打点与 `F405` `TMC2209 EN` 拉高；
   - ③ **跨轴故障传播延迟**：`F405` 限位/故障输入 → `G431` PWM 禁止；
   - ④ **实际电流衰减延迟** 与 ⑤ **机械停止时间**：须单独定义测量手段，严禁将 `MOE = 0` 或 `EN` 电平冒充相电流归零或机械停稳。
6. **CubeMX 配置维护提示**：当前 `firmware/Core/Inc/stm32g4xx_hal_conf.h` 中的 `#define HAL_FDCAN_MODULE_ENABLED` 位于 CubeMX 用户保护区外（`.ioc` 尚未启用 `FDCAN1`），后续若使用 CubeMX 重新生成代码，须确认保留该宏与 `stm32g4xx_hal_fdcan.{h,c}`。

---

## 7. 三板联调准入门槛与分级验收顺序

### 7.1 准入门槛
- `G431` 单轴单位置闭环（`0x401` / `0x301` / `0x000` / `0x700`）已通过实测验收即可启动 `G0B1 ↔ G431` 双板及三板基础联调，**不依赖 `0x211` 力矩域 MIT 阻抗控制**；`F405` 接入三板前须完成独立最小从站、协议对齐与 `EN`/故障状态实现。

### 7.2 分步执行顺序
- **Step 0（断电体检与四级测地）**：万用表测 `CANH-CANL ≈ 58–62 Ω`、各电源轨无短路、复核 `CN3 / CN10` 2/3 脚交叉、拔掉 `F405` 非隔离调试口 `U10`，分四级记录 `F405 MESS_GND` 对功率地通断，并上电核查 `B0505S` 输出电压。
- **Step 1（封波态全网静默连通）**：三板上电保持 `IDLE` 封波态，仅跑 `0x700` 与 `TPDO1` 反馈，PCAN 监视确认 Error Frame = `0`、TEC/REC = `0`。
- **Step 2（双板与单轴协议回归）**：先拉通 `G0B1 ↔ G431`（含 `G431` 切齐 `TX_QUEUE`）位置控制与超时/急停闭环，确认 `G431` 快环耗时无恶化；再独立验证 `F405` 定位、回零、硬限位与丢步故障上报。
- **Step 3（三板常规联调与高负载压测）**：三板接入统一总线稳定运行常规 `610 fps` 基线；随后由 `PCAN-USB` 注入低优先级填充帧压至 **`70%～80%`** 真实总线负载，独立统计主站周期抖动、总线帧间隔、反馈缺失、`TEC/REC/LEC/RF0L` 与滚码连续性。
- **Step 4（分级急停延迟分布验收）**：在受控空载专用工况下，按 **第 1 级 30 次（验口径与复位）→ 第 2 级 100～200 次（高负载分布与恢复基线）→ 第 3 级 ≥ 1000 次（长尾分布）** 推进，逻辑分析仪实测 `0x000 SOF → G431 封波打点 & F405 EN 拉高` 延迟（目标 `≤ 1 ms`）；自动化循环严禁削弱源码物理复位准入条件，须同步统计拒绝复位与无效样本数。
- **Step 5（逻辑与总线故障注入矩阵）**：首期验证逻辑停发指令、丢反馈、心跳超时、单节点断电离线、拔除单端 120 Ω、Bus-Off 恢复（`128×11` 隐性位）、重连滞留旧帧拦截、主站停跳（各轴本地看门狗独立停机），确认故障消除或重连后**绝不自动重新使能**。物理 CANH/L 短接与 H 对地短路延后至具备专用限能夹具后再测。
