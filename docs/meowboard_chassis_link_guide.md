# 喵板侧底盘板间链路配置指南（可直接作为提示词粘贴）

> **已过时（2026-11-24）**：板间链路已经改为 **FDCAN3 经典 CAN v0**，见
> [chassis_link_protocol.md](chassis_link_protocol.md)。本文是旧 **UART7 + C 板**
> 方案的历史记录，不要再按本文新接链路；保留仅供回退/对照。

> 用法：在**喵板工程**（`FOLDInfantry_2027/`，STM32H723）单独开一个 Claude Code 会话，
> 把本文整段作为第一条提示词发过去即可。本指南自包含，不需要喵板会话访问 C 板工程。

---

## 任务目标

在喵板工程里新增一个**底盘指令发送端**：把 DT7 遥控器解析出的归一化底盘速度指令
（vx / vy / wz + 使能位 + 小陀螺位）打包成定长帧，从 **UART7** 发给 C 板（STM32F407）。
C 板收到后自行跑完整底盘算法驱动四个 M3508。**本工程只负责"发送指令"，不负责底盘。**

## 已核实的事实（动手前可再读代码复核，但结论已确认）

1. 本工程是达妙板整机工程，框架层在 `Skywalker/`。底盘算法在
   `Skywalker/Application/Src/app_standard.c`。
2. DT7 遥控器已绑 **UART5**（`app_standard.c` 里 `UartInit(&huart5, Dt7RxCallback)`），
   解析结果在全局 `g_dt7_object`（`Skywalker/Device/Inc/dev_dji_dt7.h`）。板上对应的是
   **SBUS 3-pin 接口的信号脚 PD2/UART5_RX**（手册管脚配置图；正文表格里的 `PC02` 是笔误），
   UART5 在 CubeMX 中为 **仅接收**（100k、8E2）。
3. **UART7 是空闲口**：`Core/Src/usart.c` 已配成 921600 8N1、RX+TX 双 DMA、IRQ handler
   齐全；`Skywalker/BSP/Src/bsp_uart.c` 的 `UartIndex()` 已登记 `huart7`；正常业务里没有任何
   `UartInit(&huart7, ...)`。用它做板间链路**零硬件改动**。
4. 算法层 `Skywalker/Algorithm/Src/alg_crc.c` 提供 `GetCrc16()`（反射式 CCITT 表
   poly 0x8408、init 0xFFFF，即 CRC-16/MCRF4XX），C 板用的是**同一份**，直接复用即可，
   不要另写 CRC。
5. 新增的 `.c` 放在 `Skywalker/Application/Src/` 会被 CMake 的 glob 自动编译（本工程用 glob；
   若你发现是显式文件列表，需手工加一行）。
6. 本工程 `kStandardRemoteSwitchSafeModeEnabled = 0`，所以 `StandardIsSafeMode()` 只判
   「DT7 是否在线」；使能位 = DT7 在线即可。

## 要新增的文件（照抄，注意头文件路径与本工程一致）

### `Skywalker/Application/Inc/app_chassis_link.h`

```c
#ifndef APP_CHASSIS_LINK_H
#define APP_CHASSIS_LINK_H

#include <stdbool.h>
#include <stdint.h>

// 喵板 -> C 板底盘指令帧，定长 16 字节，与 C 板逐字节一致，字段顺序/字节序/帧头都不能改。
#pragma pack(push, 1)
typedef struct {
  uint8_t head[2];     // 帧头 'C','B'
  uint8_t seq;         // 帧序号，每发一帧 +1，溢出回绕
  uint8_t flags;       // bit0=使能；bit1=小陀螺；其余保留=0
  int16_t vx;          // 归一化 vx × 10000，∈[-10000,10000]
  int16_t vy;          // 归一化 vy × 10000
  int16_t wz;          // 归一化偏航角速度 × 10000（不含小陀螺偏置）
  int16_t reserved_0;  // 保留，必须 0
  int16_t reserved_1;  // 保留，必须 0
  uint16_t crc16;      // 对前 14 字节 GetCrc16，小端（低字节在前）
} ChassisCommandFrame;

// C 板 -> 喵板反馈帧，定长 20 字节（本侧只收，可选用于诊断）。
typedef struct {
  uint8_t head[2];        // 帧头 'C','F'
  uint8_t seq;
  uint8_t link_online;    // 1=C 板认为链路在线
  int16_t wheel_omega[4]; // 四轮转速 ×10000（rad/s）
  uint8_t temperature[4]; // 四轮温度（℃）
  uint8_t error_code;     // bit0=指令超时
  uint8_t reserved;
  uint16_t crc16;
} ChassisFeedbackFrame;
#pragma pack(pop)

enum { kChassisLinkScale = 10000 };

void ChassisLinkInit(void);
void ChassisLinkSendCommand(float vx, float vy, float wz,
                            bool enable, bool auto_spin);

#endif  // APP_CHASSIS_LINK_H
```

### `Skywalker/Application/Src/app_chassis_link.c`

```c
#include "app_chassis_link.h"

#include <string.h>

#include "alg_crc.h"
#include "bsp_uart.h"
#include "usart.h"  // 提供 huart7 的 extern 声明

enum {
  kCommandHead0 = 'C',
  kCommandHead1 = 'B',
  kFlagEnable = 0x01U,
  kFlagAutoSpin = 0x02U,
};

static uint8_t g_chassis_link_seq;
static volatile bool g_chassis_link_initialized;

// UART7 接收回调（中断上下文）。底盘纯发送场景可留空；若要做链路诊断，
// 在此按 'C','F' 帧头 + CheckCrc16 解析 ChassisFeedbackFrame 即可，不要做阻塞调用。
static void ChassisLinkRxCallback(uint8_t *rx_buffer, uint16_t rx_length) {
  (void)rx_buffer;
  (void)rx_length;
}

void ChassisLinkInit(void) {
  if (g_chassis_link_initialized) {
    return;
  }
  g_chassis_link_initialized = true;
  UartInit(&huart7, ChassisLinkRxCallback);
}

void ChassisLinkSendCommand(float vx, float vy, float wz,
                            bool enable, bool auto_spin) {
  ChassisCommandFrame frame;
  memset(&frame, 0, sizeof(frame));
  frame.head[0] = kCommandHead0;
  frame.head[1] = kCommandHead1;
  frame.seq = g_chassis_link_seq++;
  frame.flags = 0U;
  if (enable) {
    frame.flags |= kFlagEnable;
  }
  if (auto_spin) {
    frame.flags |= kFlagAutoSpin;
  }

  float cvx = vx < -1.0f ? -1.0f : (vx > 1.0f ? 1.0f : vx);
  float cvy = vy < -1.0f ? -1.0f : (vy > 1.0f ? 1.0f : vy);
  float cwz = wz < -1.0f ? -1.0f : (wz > 1.0f ? 1.0f : wz);
  frame.vx = (int16_t)(cvx * (float)kChassisLinkScale);
  frame.vy = (int16_t)(cvy * (float)kChassisLinkScale);
  frame.wz = (int16_t)(cwz * (float)kChassisLinkScale);

  frame.crc16 = GetCrc16((uint8_t *)&frame,
                         (uint16_t)(sizeof(frame) - sizeof(uint16_t)));
  UartTransmit(&huart7, (uint8_t *)&frame, (uint16_t)sizeof(frame));
}
```

## 要改的接线点（`Skywalker/Application/Src/app_standard.c`）

> 本工程最终采用「占用原 Chassis 任务槽位」的方案：底盘控制已搬到 C 板，原 Chassis
> 任务改为板间链路转发；Manager / Gimbal / Shoot 的强钩子改为 `Legacy*` 静态函数保留
> （不删除实现），框架自动回落到 `app_task.c` 的 weak 空钩子。

### 1) 顶部加 include

在文件顶部其它 `#include` 附近加：

```c
#include "app_chassis_link.h"
```

### 2) 初始化（`ChassisTaskInit`）

```c
uint32_t ChassisTaskInit(void) {
  UartInit(&huart5, Dt7RxCallback);  // DT7，PD2/SBUS 接口
  ChassisLinkInit();                 // UART7 板间链路
  return kStandardChassisPeriodMs;   // 2ms 任务节拍
}
```

> 这里**不调用 `StandardSharedInit()`**：它会初始化电机、BMI088、达妙 yaw 使能等，
> 与本转发任务无关；转发只需要 UART5 + UART7。

### 3) 发送（`ChassisTaskLoop`，2ms 节拍、5 分频 = 10ms 一帧）

```c
void ChassisTaskLoop(void) {
  static uint8_t divider;

  if (StandardIsUnitTestMode()) {
    return;
  }
  divider++;
  if (divider < (uint8_t)kStandardChassisLinkDivider) {
    return;
  }
  divider = 0U;

  float vx = StandardClamp(-StandardRcNormalize(g_dt7_object.rocker.ch3) -
                               (float)g_dt7_object.key.w +
                               (float)g_dt7_object.key.s,
                           -1.0f, 1.0f);
  float vy = StandardClamp(StandardRcNormalize(g_dt7_object.rocker.ch2) +
                               (float)g_dt7_object.key.a -
                               (float)g_dt7_object.key.d,
                           -1.0f, 1.0f);
  float wz = StandardClamp(
      StandardChassisYawRateCommand() / kStandardMaxOmegaRadps, -1.0f, 1.0f);

  ChassisLinkSendCommand(vx, vy, wz, !StandardIsSafeMode(),
                         StandardAutoSpinIsEnabled());
}
```

> `StandardClamp / StandardRcNormalize / StandardChassisYawRateCommand /
> StandardIsSafeMode / StandardAutoSpinIsEnabled` 都是 `app_standard.c` 里的 `static` 函数，
> 在同文件的 `ChassisTaskLoop` 里可直接调用。`StandardChassisYawRateCommand()` 内部已含
> 拨轮死区并 clamp 到 `±kStandardMaxOmegaRadps`，除以 `kStandardMaxOmegaRadps` 后即落在 [-1,1]。

## 硬性约束（务必遵守）

1. **不删除任何任务实现。** 原底盘驱动 `StandardChassisControl()`（`FdcanTransmit(&hfdcan3, ...)`）
   和四个任务的旧钩子都以 `Legacy*` 静态函数原样保留，只是不再被调用；将来要恢复，
   把 `Legacy` 前缀去掉、恢复原钩子名即可。
2. 发送端与接收回调里都**不得出现任何阻塞调用**（无 `HAL_Delay`、无长循环、无 `printf`）。
3. 帧头字符、字段顺序、字节序、CRC 计算范围（除 crc16 外的前 N 字节）必须与上面代码一致，
   否则 C 板直接丢帧。
4. 若本工程 `usart.h` 的 `huart7` extern 声明缺失或名字不同，先确认 `Core/Inc/usart.h` 里
   `extern UART_HandleTypeDef huart7;` 存在（已核实存在）。

## 验收标准

1. **编译通过**（0 error，0 warning）。
2. **示波器/逻辑分析仪看 PE8（UART7_TX）**：应持续看到 921600 波形，每 10ms 一帧 16 字节，
   帧头两字节是 `0x43 0x42`（'C''B'），seq 逐帧 +1。
3. **联调**：UART7_TX(PE8)→C 板 USART1_RX（PB7，4-pin 口 Pin1）、UART7_RX(PE7)←
   USART1_TX（PA9，Pin2）、GND 共地（Pin3；Pin4 是 5V，不接）后，C 板应判定链路在线
   （可从 C 板反馈帧的 `link_online=1` 或 C 板日志确认）。注意 C 板外壳丝印是交叉的：
   丝印 “UART2” 才是 STM32 USART1 的 4-pin 口。
4. 动遥控器：C 板四轮随 **左杆**（ch3 前后 / ch2 左右）+ WASD + 拨轮/QE 响应；
   DT7 拔掉后 C 板 100ms 内停车。
