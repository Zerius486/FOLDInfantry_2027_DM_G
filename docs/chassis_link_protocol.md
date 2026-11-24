# 底盘板间通信协议（喵板 ⇄ C 板）

> 目标：喵板（达妙板，STM32H723）接收 DT7 遥控器数据，把归一化底盘速度指令通过
> UART 下发；C 板（STM32F407）接收指令帧，跑完整底盘算法，驱动四个 M3508。

---

## 1. 物理层

| 项 | 值 |
|---|---|
| 接口 | UART，全双工 |
| 波特率 | 921600 |
| 数据位 / 校验 / 停止位 | 8 / 无 / 1（8N1） |
| 流控 | 无 |
| RX 机制 | DMA + 空闲中断（`HAL_UARTEx_ReceiveToIdle_DMA`，两板同） |

**端口与引脚：**

| 侧 | 端口 | TX | RX |
|---|---|---|---|
| 喵板 | UART7 | PE8 | PE7 |
| C 板 | **USART1**（4-pin UART1 口，外壳丝印 “UART2”） | PA9 | PB7 |
| C 板（备用） | USART6（3-pin 口） | PG14 | PG9 |

**交叉接线（以 C 板固件为准：`app_chassis_link.c` 里 `kChassisLinkUart = {&huart1}`）：**

- 喵板 UART7_TX(PE8) → C 板 USART1_RX（PB7，4-pin 口 **Pin1 RXD**）
- 喵板 UART7_RX(PE7) ← C 板 USART1_TX（PA9，4-pin 口 **Pin2 TXD**）
- 两板 GND 共地（Pin3）
- **Pin4 是 5V，不要接**（两板各自供电）

**TX 对 RX，不能同名直连。** C 板手册明确写了外壳丝印是交叉的：**外壳丝印 UART1 = STM32
USART6**（3-pin），**外壳丝印 UART2 = STM32 USART1**（4-pin）——按引脚名 PA9/PB7 接最稳，
不要按外壳丝印找口。

---

## 2. 帧格式

两帧均为**小端**、`#pragma pack(1)` 紧密排布。CRC16 为 `alg_crc.c::GetCrc16`（init
0xFFFF，反射式 CCITT 表 poly 0x8408，即 **CRC-16/MCRF4XX**；两板算法层字节相同），
计算范围是**除 crc16 字段外**的全部字节，`crc16` 字段本身小端存放（低字节在前）。

### 2.1 指令帧（喵板 → C 板）`ChassisCommandFrame`，定长 16 字节

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0–1 | head | uint8[2] | 帧头 `'C'(0x43)` `'B'(0x42)` |
| 2 | seq | uint8 | 帧序号，每发一帧 +1，溢出回绕 |
| 3 | flags | uint8 | bit0=使能；bit1=小陀螺；bit2–7 保留=0 |
| 4–5 | vx | int16 | 归一化 vx × 10000，∈[-10000,10000] |
| 6–7 | vy | int16 | 归一化 vy × 10000 |
| 8–9 | wz | int16 | 归一化偏航角速度 × 10000 |
| 10–11 | reserved_0 | int16 | 保留，必须 0 |
| 12–13 | reserved_1 | int16 | 保留，必须 0 |
| 14–15 | crc16 | uint16 | 对偏移 0–13 的 `GetCrc16`，小端 |

### 2.2 反馈帧（C 板 → 喵板）`ChassisFeedbackFrame`，定长 20 字节

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0–1 | head | uint8[2] | 帧头 `'C'(0x43)` `'F'(0x46)` |
| 2 | seq | uint8 | 帧序号 +1 回绕 |
| 3 | link_online | uint8 | 1=最近指令未超时；0=链路断 |
| 4–11 | wheel_omega[4] | int16[4] | 四轮实测转速 ×10000（rad/s） |
| 12–15 | temperature[4] | uint8[4] | 四轮电机温度（℃） |
| 16 | error_code | uint8 | bit0=指令超时；其余保留 |
| 17 | reserved | uint8 | 保留，必须 0 |
| 18–19 | crc16 | uint16 | 对偏移 0–17 的 `GetCrc16`，小端 |

---

## 3. 定标与语义

- **vx / vy / wz 均为归一化值 ∈ [-1,1]**，乘 `kChassisLinkScale = 10000` 变 int16。
  - `+vx` = 车头向前；`+vy` = 车头向左；`+wz` = 逆时针（俯视）。
- **使能位（flags bit0）**：1 = 允许底盘动作。来源为喵板 `!StandardIsSafeMode()`，
  即「DT7 在线 && 不在开关安全模式」。
- **小陀螺位（flags bit1）**：1 = 开启小陀螺。来源为喵板 `SwitchIsUp(sw1)`。
- **wz 不含小陀螺偏置**：C 板收到后自己 `desired_yaw_rate = wz × kStandardMaxOmegaRadps`
  并自行叠加 `kStandardChassisAutoSpinOmegaRadps`。喵板若再叠一次会重复。
- C 板收到 vx/vy/wz 后，**自己做**场向旋转（用 C 板自己 IMU 的 yaw）、yaw 速率反馈阻尼、
  正交轮解算、功率限制与 `DjiMotorCurrentCalculate` —— 与喵板原生底盘算法逐行一致。

---

## 4. 定时与超时

| 方向 | 周期 | 说明 |
|---|---|---|
| 指令帧 | 10 ms（100 Hz） | 喵板 Chassis 任务里发（2 ms 节拍，5 分频） |
| 反馈帧 | 10 ms | C 板 Manager 任务里发 |
| 指令超时 | 100 ms | C 板 `kChassisLinkOfflineTimeoutMs`，超时清 vx/vy/wz、撤使能、停车 |

超时语义与喵板 DT7 失联（`kStandardDt7OfflineTimeoutMs = 100`）同一套安全逻辑。

---

## 5. 喵板侧输入量推导（发送前）

在喵板 `ChassisTaskLoop()` 里（任务节拍 2 ms，每 5 拍执行一次），用 `g_dt7_object`
计算（公式照抄 `StandardChassisKinematics` 的输入段）：

```c
vx = clamp(-StandardRcNormalize(rocker.ch3) - key.w + key.s, -1, 1);
vy = clamp( StandardRcNormalize(rocker.ch2) + key.a - key.d, -1, 1);
wz = clamp(StandardChassisYawRateCommand() / kStandardMaxOmegaRadps, -1, 1);
enable     = !StandardIsSafeMode();
auto_spin  = StandardAutoSpinIsEnabled();   // == SwitchIsUp(sw1)
```

其中 `StandardChassisYawRateCommand()` 内部已含拨轮死区，并 clamp 到
`[-kStandardMaxOmegaRadps, +kStandardMaxOmegaRadps]`，故 `/maxOmega` 后天然落在 [-1,1]。

---

## 6. 安全链（整条链路）

1. 喵板 DT7 失联（>100 ms 无帧）→ `StandardIsSafeMode()` 为真 → 使能位 = 0 下发。
2. C 板收不到合法指令帧（>100 ms）→ `ChassisLinkUpdate()` 清 vx/vy/wz、撤使能。
3. C 板 `StandardIsSafeMode()`（看 `ChassisLinkIsOnline()` 与使能位）→ 停车并发送
   0 电流，四轮锁死。
4. 任一 CRC 错、帧头错位 → 丢弃该帧并计数，不改变当前指令（粘性保持上一帧安全值）。

---

## 7. 喵板外设占用（已核实，2026-10-23）

**电机全部走 CAN，不走 UART。**

| 总线 | 引脚 | 挂的设备 |
|---|---|---|
| FDCAN1 | PD0 RX / PD1 TX | GM6020 pitch（`kStandardPitchOnFdcan1 = 1`，0x20B 反馈 / 0x2FE 控制） |
| FDCAN2 | PB5 RX / PB6 TX | 达妙 yaw 电机（`DmMotor`）+ 摩擦轮×2（0x201/0x202） |
| FDCAN3 | PD12 RX / PD13 TX | 底盘 M3508×4（0x201–0x204）+ 拨弹电机（0x205） |

**UART 占用：**

| 端口 | 引脚 | 参数 | 用途 | 状态 |
|---|---|---|---|---|
| USART1 | PA9/PA10 | 921600 | 裁判系统（`kStandardRefereeEnabled=0`，未调用 `UartInit`） | 预留 |
| USART2 | PD5/PD6 + PD4(DE) | 1M RS485 | 无（仅单测 `app_unit_test.c` 绑定） | **闲置** |
| USART3 | PD8/PD9 + PB14(DE) | 1M RS485 | 无（仅单测绑定） | **闲置** |
| UART5 | **PD2（SBUS 接口）** | 100k 8E2（HAL 9B+EVEN+2STOP），**仅 RX** | DT7 遥控器 | 占用 |
| **UART7** | **PE7 RX / PE8 TX** | **921600 8N1 + DMA** | **无** | ✅ **板间链路选用** |
| USART10 | PE2/PE3 | 921600 | 视觉（`kStandardVisionEnabled=0`，未调用 `UartInit`） | 预留 |

> **UART5 引脚以管脚配置图为准**：SBUS 接收机接口的信号脚是 **PD2/UART5_RX**，
> 且工程里 `huart5.Init.Mode = UART_MODE_RX`（只收不发）。手册第 6 页正文的 SBUS 表
> 把信号脚写成 `PC02`，与同版 V1.1 管脚配置图及 CubeMX 的
> `SBUS_TX__UART_RX_Pin = GPIO_PIN_2`（GPIOD）矛盾，**以 PD2 为准**。
> PC12 实际引到 24Pin 扩展口第 19 脚（SPI3_MOSI），不参与 DT7 接收。
>
> 为什么不用空闲的 USART2/USART3：它们是 **RS485 差分**（板上有收发器 + DE 脚），
> 不能直接当 TTL 接到 C 板；UART7 是纯 TTL，且参数（921600 8N1）与 C 板 USART1 完全一致。
> 24Pin 扩展口还引出 UART8（PE0/PE1）与 UART9（PD14/PD15），但本工程未在 CubeMX 中配置。
