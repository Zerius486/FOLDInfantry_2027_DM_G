# Yaw 工作续接记录 / Checkpoint

> 最新第24节（2026-12-16）：G 板实板标定确认 G 原始 Z 陀螺与 C 同为俯视逆时针正，原 `kStandardGimbalYawWorldRotationSign=-1` 会与 C 叠成 2a；已改为 `+1` 并同步修正测试；G Debug/Release 已重编，**待烧录新 G 镜像并做同转/单转云台实车验证**。详见[IMU 手性标定记录](imu_sign_calibration.md)。

> 第23节为C实板只读诊断：已测到约+97度同转响应及静止偏移；G 读数对比已于第24节完成，结论是原 -1 符号错误；当前烧录镜像需更新为第24节新 G 固件。

> 后续第22节：同步转动 a 度却出现约 2a 空间平移角的诊断。只增加离线回归，未改生产代码／固件；当前烧录镜像仍为第21节。

更新日期：2026-12-15。**最新第21节：用户确认第20节IMU符号正确；现按顺序反转遥控左右，再把平移向量逆时针90度。仅改G发送端两处表达式，IMU符号、拨轮、Yaw／Pitch、积分和C固件不动；漂移仍只给方案。当前只烧G的axes镜像。**

最新 G 烧录文件及验证边界详见[平移操作轴对齐](g_imu_axis_alignment.md)；原理与历史见[G IMU 朝向平移说明](g_imu_direction_control.md)；[第17节底盘恢复补丁](chassis_translation_repair.md)保留为历史记录，Yaw 直接控制原理仍见[第16节说明](yaw_direct_control.md)。

> **续接时先读本文件，再读 `docs/yaw_control_validation.md` 和 `docs/chassis_link_protocol.md`。**
> 本文件记录当前真实代码、已执行验证和未完成事项，不是整车验收通过证明。用户已确认两板 IMU 标定/恢复源码修改、离线回归和编译；**未授权本轮烧录、复位、写目标变量、使能或启动车辆。** 修复阶段没有连接/操作目标板；此前只读诊断是独立阶段。

## 1. 工作目录与需求

- G 板：`C:/ADMIN/robomaster/programs/2027/FOLDInfantry_2027_DM_G`，当前会话主目录。
- C 板：`C:/ADMIN/robomaster/programs/2027/FOLDInfantry_2027_DM_C`，同级独立 Git 仓库。
- 用户描述：小速度 Yaw 尚稳定，稍大给定或回中后外扰，可能出现摆幅持续增长、不收敛。
- 用户补充：只动 Pitch 不会出现被怀疑的 Yaw 串扰。因此安装轴/Pitch 串扰不是本轮优先假设，但 IMU 与控制对象刚性连接和方向约定仍是硬件前提。
- 用户授权：允许直接修复所有与 Yaw 相关的问题，无需每个源码改动单独确认。用户希望可以在其休息期间继续软件工作。
- 用户要求：在工作告一段落时把已做工作保存到 Markdown，防止额度或上下文中断；本文件即为续接依据。最新修复确认及硬件权限限制见第13节。
- 这是 RM 竞赛机器人控制调试。前序回答曾不恰当地一概排除云台稳定性调试，后续已纠正；不要沿用那个错误结论。

## 2. 必须保留的工程状态

两工程在任务开始前已有暂存和未暂存修改，主要在 `app_robot.c`、`app_chassis_link.c/.h` 和协议文档。本轮没有提交、没有重新暂存、没有重置这些修改。

**不要执行 `git reset --hard`、整文件恢复到 HEAD，或把当前暂存区当成干净基线。** 当前 `MM` 代表暂存区与工作树都有内容，需要一并理解和保留。

两工程都是 STM32H723 + HAL + FreeRTOS/CMSIS-RTOS2 + Skywalker。

- G Manager 10 ms：初始化本板 BMI088、键鼠处理等。
- G Gimbal 2 ms：IMU 航向、P1/P2 折叠机构、Yaw 外环。
- G Chassis 2 ms，每 5 拍发送：DT7 驾驶指令、Yaw 请求。
- G Shoot 2 ms：本地发射子系统，本轮没有改其控制逻辑。
- C Chassis 2 ms：车轮控制、本地 BMI088、DM4310 速度模式。
- C Manager 10 ms：板间超时维护及反馈。

物理总线不要搞反：

| 设备 | G 板 | C 板 |
|---|---|---|
| 板间链路 | FDCAN1，PD0/PD1 | FDCAN2，PB5/PB6 |
| Pitch | FDCAN2，P1 ID1/Master0x11，P2 ID2/Master0x12 | 不在 C |
| 大 Yaw | 不在 G 直接驱动 | FDCAN1，ID3/Master0x13，速度命令 ID0x203 |
| 车轮 | 不在 G 直接控制 | FDCAN3，4×M3508 |
| 发射电机 | FDCAN3 | 不在 C |

## 3. 本轮前已处理的失效保护

这些修改仍保留，部分在 G 的暂存区中，不能因 `git diff` 没显示就认为不存在：

1. C `ChassisStop()` 明确将 Yaw `given_omega` 清零，避免 0x100 失效后仍发 0x101 留下的非零值。
2. C 取消驱动故障时反复自动清错/重新使能。
3. C 初次使能也必须有整车与 Yaw 许可，不能初始化时主动运行。
4. C 电机无反馈/失能/故障时给零速。
5. G 两路 Pitch 任一路失联、失能或报错，退回 Idle、撤销展开许可；恢复时从实测角保持，不自动恢复 Yaw。
6. G 不再使用过期 0x112 的旧 IMU 就绪位猜平移坐标系。
7. getter 的数据快照与在线判断放在同一临界区。

## 4. 本轮核心发现与正常控制结构修改

### 4.1 原控制式存在延迟下的发散反例

原 G 正常路径：

```text
u = 6 * wrap(target_yaw - measured_yaw) - measured_gimbal_yaw_rate
C: u -> DM4310 velocity mode
```

DM4310 本身闭合速度环，再把云台实测速度以无滤波、单位增益跨 CAN 反馈到速度目标，不等同于给电流/力矩控制加阻尼。

已在可重复 PC 测试里证明：理想速度执行器 + 一拍 10 ms 延迟，初始角度 0.001 rad，原式约 3 s 后增长到 0.123 rad。这是结构不保证稳定的**反例**，不是实车参数辨识，不能直接声称已唯一确认实车根因。

### 4.2 已实现的新结构

新增两板相同的纯 C 模块：

- `Skywalker/Algorithm/Inc/alg_yaw_velocity.h`
- `Skywalker/Algorithm/Src/alg_yaw_velocity.c`

G：

```text
摇杆 -> 连续重映射死区 -> 输入加速度限制
目标角积分 + 鼠标增量
world_rate = operator_rate + Kp * wrap(target - measured_yaw)
世界系速度限幅/斜率限制
0x101 v2
```

C：

```text
joint_rate = world_rate - local_chassis_gyro_rate
motor_rate = installation_sign * joint_rate
关节速度/加速度限制 -> DM4310 内部速度环
```

**无效命令要直接关节零速，不能拿世界系零速继续减底盘速度。** 当前代码已按此处理。

- G 新控制配置在 `app_robot.c` 的 `kStandardYawConfig`，不要再改 Legacy 的 Kp6。
- 新位置 Kp=4 s⁻¹，世界系速度上限=3 rad/s，输入加速度=8 rad/s²，世界系输出加速度=20 rad/s²。
- 持续操作时的目标超前上限=0.35 rad；纯被动外扰不重新定义保持航向。
- C 关节速度上限仍为5 rad/s，斜率40 rad/s²。
- C 安装方向保留实车原值 `kChassisYawDirectionSign=-1`，没有凭猜测翻转。
- G/C 陀螺方向保留原来的 +1。
- 小陀螺只使底盘增加自转，G 不再吞掉操作手 Yaw 输入；C 本地抵消底盘速度。
- 两个旧参数已重命名为 `kLegacyGimbalYawFieldKp`、`kLegacyGimbalYawMotorSign`，只用于未挂任务入口的旧单板路径。
- 电机内部 PID、Flash 参数、IMU 带宽均未改动；Pitch 轨迹和四轮速度 PID 也未改。

### 4.3 G 板额外修复

- 摇杆死区改为连续映射，避免刚出死区立即跳到约 0.15 rad/s。
- Manager 不再改写航向目标，只在临界区投递鼠标增量；Gimbal 唯一写目标。
- `g_yaw_control` 为可调试状态：target_angle、input_rate、world_rate、error、active。
- 禁用、DT7 丢失、Pitch 联锁不满足、C/G IMU 不可用、C 故障、单向命令丢失时复位目标/斜坡，恢复不追旧目标。
- G 发送任务原子读取 rate/valid/tick；Gimbal 结果超过10 ms 未更新，不继续转发有效旧值。
- IMU 非有限读数不进入控制；长 dt 不积分巨大角度，控制 dt 必须在0..20 ms内。
- Pitch 回调增加 DLC=8 和帧内电机 ID 检查。
- G 原正常 Yaw 函数的旧视觉直接速度接管分支已被手动串级路径替代。`kStandardVisionEnabled` 当前仍为0；本轮没有验证视觉功能。**如果后续要开启视觉，需明确适配世界系速度、新鲜度及源切换，不能直接打开开关后假设仍与旧版等价。**

### 4.4 C 板额外修复

- 去除“轮速低就学习陀螺零偏”，避免真实底盘转动或反馈缺失时把补偿所需速度学没。
- 驱动故障在 ISR 锁存 `yaw_fault_latched`，不因之后一帧恢复正常就自动复位；回传给 G。
- 电机反馈超时从500 ms缩短至100 ms。
- 仅在有效请求下维护使能；已正常运行不反复发0xFC。
- 重试前先发零速，最多100 ms一次。
- 移除临时自动正反转台架模式，当前没有无人触发的自动转动测试分支。
- 反馈增加两路命令都在线的确认：C 传 `ChassisLinkIsYawOnline() && ChassisLinkIsOnline()`，G 用它防止单向失联时持续积累目标。
- C IMU 非有限读数或超过20 ms的异常周期会撤销 IMU 就绪，Yaw 不再继续依赖该测量。

## 5. CAN v2：两块板必须配套更新

`kChassisLinkVersion=2`。旧版有版本的消息会拒收；不可只烧 G 或只烧 C。

- `0x100` flags bit2：显式场地系平移；bit3保留0；高半字节=2。
- `0x101`：世界系云台角速度 ×1000；不是原来的关节速度。4..7字节必须0，接收端已检查。
- `0x112` bit0：C 收到0x100/0x101两路均在线；bit1：100 ms内有电机反馈；bit2：C IMU就绪；bit3：C Yaw故障锁存；高半字节=2。
- getter 中拷贝/在线判断在同一临界区。
- 四路有 seq 的流在超时后可重新同步，解决对端重启从0计数时长期被判旧帧。
- seq delta只接受1..127，拒绝0和128..255。
- 原始电机 angle/omega 仍是电机方向/协议量程，仅遥测，不拿未展开的±12.5 rad角替代IMU。

平移仍采用原来双陀螺换系，不凭空猜编码器零位：

```text
G: 云台系 -> R(phi) -> 场地系
C: 若bit2=1且IMU可用，R(-psi) -> 车体系
```

C 不因自身 IMU 刚恢复而对 bit2=0 的旧车体系命令再旋转。需要场地系但C IMU失效时平移为零。双陀螺初始参考仍要求上电前向对齐，或配置已测初始偏角；长期相对漂移未被绝对参考消除。

## 6. 标定和 CAN 传输

### BMI088（两板驱动相同）

`Bmi088CalibrateGyroOffset()` 旧阻塞 API 仍供未挂载 Legacy/测试使用；当前活动两板任务改为共用 `dev_bmi088_yaw`，详见第13节：

- 不先清零旧 offset；只在整组候选通过后提交。
- 拒绝非有限数据、明显变化运动和明显匀速转动。
- 当前阈值：任一轴范围 >0.05 rad/s 或均值绝对值 >0.1 rad/s 报运动。
- 极慢匀速与偏置无法仅靠这项检查分开，仍应静止上电。
- 活动任务不再三次失败后永久停住：200 ms 等待后收集至少400 ms且至少200样本的窗口，拒绝则继续下一窗口；故障/长间隔后重新等待与标定。没有改变上述判稳数值，也没有绕过就绪联锁。

### CAN

- 关闭自动重传：G FDCAN1、C FDCAN1/2。
- 对应 `.ioc` 和 `Core/Src/fdcan.c` 都已同步。
- 其他电机总线保持原设置。
- BSP 两板新增 `tx_enqueue_count` / `tx_drop_count`，后者记录 HAL 入队失败。入队成功不等于 ACK。
- 没有设置电机端通信看门狗参数，没有写电机 Flash；电机总线完全断线后的硬件保护仍需核实。

## 7. 已新增的测试和文档

测试位于 **G 工程** `tests/yaw/`：

- `CMakeLists.txt`
- `test_yaw.c`：纯算法与900组动态模型。
- `test_link.c`：分别编译两板真实板间解析器。
- `test_chassis_task.c`：真实抽取的 C 任务/控制函数，模拟外设。
- `test_gimbal_task.c`：真实抽取的 G 航向/Pitch函数，模拟外设。
- `test_calibration.c`：真实抽取的标定函数。
- `extract_functions.pl`：构建时提取真实函数，不是手写控制副本。
- `stubs/fdcan.h`、`stubs/bsp_fdcan.h`、`stubs/cmsis_os2.h`。

文档：

- 两板 `docs/chassis_link_protocol.md` 已同步成 v2 文档。
- 两板 `docs/yaw_control_validation.md` 已同步，描述修改原理、测试范围、变量和实车验收边界。
- 本续接文件保存在 G 工程。

前序新增的两个 PowerShell 文件仍在 G 工程，未跟踪：

- `tools/check-yaw-swing.ps1`
- `tools/test-check-yaw-swing.ps1`

它们只做离线 CSV 摆动检查，语法解析通过，但功能执行被本机 PowerShell 执行策略阻止；申请进程级策略修改也被权限系统拒绝。**不要绕过拒绝执行它们，不要把它们写成已通过功能测试。** 当前主要回归已经使用原生 GCC/CMake，不依赖这两个脚本。

## 8. 历史验证：2026-12-14 控制结构阶段（现以第13节为准）

### PC 回归：9/9 CTest

最后一次运行已通过：

1. `yaw_velocity_dynamics`
2. `link_G_real_parser`
3. `link_C_real_parser`
4. `shared_yaw_header`
5. `shared_yaw_source`
6. `chassis_task_real_functions`
7. `gimbal_task_real_functions`
8. `calibration_real_functions`
9. `shared_gyro_calibration`

动态组合为900组：时间常数5..150 ms、额外链路延迟0..40 ms、增益0.7/1/1.3、底盘0/±4 rad/s、两种电机安装方向、操作和外扰两条轨迹，带报文量化。最后尾段角度误差门限0.012 rad。模型是一阶速度环，未包括真实机械共振。

真实函数测试包括：两路许可16组合、底盘补偿、使能节流、反馈/IMU超时、故障锁存、坐标系切换、G许可丢失恢复、单向命令失联、两路Pitch失联/失能/故障及恢复、启动标定数据异常。两板真实解析器测试包含旧版本拒收、DLC/保留字节、序号回绕/半圈歧义和超时重同步。

### 两板 Debug / Release：4个构建全部成功

| 板卡/配置 | Flash | RAM_D1 |
|---|---:|---:|
| G Debug | 114944 B | 81640 B |
| G Release | 63780 B | 80272 B |
| C Debug | 103816 B | 78152 B |
| C Release | 60192 B | 78152 B |

四个最终构建日志中没有匹配到编译器 warning/error。

Release 最初失败原因是两个目录复制了老 `FOLDInfantry_2027_DM` 的 CMakeCache，指向错误源目录，不是源码编译失败。已查看缓存并用 `cmake --fresh` 重建生成元数据，随后两板 Release 都成功；没有删除或重置源码。

日志（各自工程目录下）：

- `build/yaw-debug-build.log`
- `build/yaw-release-build.log`
- PC CTest 结果：G `build/yaw-host/Testing/Temporary/LastTest.log`

`git diff --check` 两板均无空白错误；Git 会提示 LF 将转 CRLF，这不是编译错误。

### 历史 ELF SHA-256（本地文件现已被第13节新构建替换）

```text
G build/Debug/h7_framework.elf
 a5ac8562a9dc521774d635aca4e3a50d475d89b388e0d9df7eb4152421a87cee
G build/Release/h7_framework.elf
 a37aeff7e9a2173bbfbb95c372ce9ff73d836838a8711dc6f980a3f71fe737e9
C build/Debug/h7_framework.elf
 ed1f97eeaa0d10d582300d21e3c1bb3d94911555fd69ebf4ba77dceeafec2680
C build/Release/h7_framework.elf
 52bb0ed454b0b37e7e8e5ad690bb91cec097b085a43e9c802782ec8c1f71fe44
```

**没有烧录，没有启动车辆，没有实车抗扰或操控手感数据，没有宣称整车稳定性验收通过。**

## 9. 重跑命令

以下从 G 工程根目录执行：

```sh
# 主机测试；原生 GCC，不是 ARM GCC
cmake -S tests/yaw -B build/yaw-host -G Ninja -DCMAKE_C_COMPILER=C:/msys64/mingw64/bin/gcc.exe -DCMAKE_BUILD_TYPE=Debug
cmake --build build/yaw-host
ctest --test-dir build/yaw-host --output-on-failure

# G 固件
cmake --preset Debug
cmake --build build/Debug -j 8
cmake --preset Release
cmake --build build/Release -j 8

# C 固件（正常已生成的目录）
cmake --build ../FOLDInfantry_2027_DM_C/build/Debug -j 8
cmake --build ../FOLDInfantry_2027_DM_C/build/Release -j 8

# 状态检查
 git status --short
 git -C ../FOLDInfantry_2027_DM_C status --short
 git diff --check
 git -C ../FOLDInfantry_2027_DM_C diff --check
```

本机已有 CMake4.4.4、Ninja、ARM GNU工具链、MinGW GCC16.2、Perl。`python`、`python3`、`node` 不在当前 PATH，不要默认用这些工具。无需为主机测试改变 PowerShell 策略。

## 10. 接下来该做什么

1. 先复核两工程状态和本文件是否仍对应当前源码；不撤销用户改动，不自动提交。
2. 如果继续改代码，更新测试并重跑当前15项回归和对应固件；有失败就如实记录，不用增加仿真数量替代真实函数覆盖。
3. 手动 Yaw 新结构、软件失效路径、协议与两板构建已完成一轮；当前没有已知未解决的编译或回归失败。
4. **尚不能静态确定实车是否已经消除摆动。** 4310内部速度PID、安装符号、机械刚性/回差、供电和IMU实际固定位置尚无实测证据，不能凭900组模型声称全部排除。
5. 如果用户后续要使用视觉，先处理第4.3节说明的接管/新鲜度适配，不要悄悄当成已支持。当前默认视觉关闭，手动Yaw路径已测。
6. 对当前平移双陀螺方案保留上电对齐和长期漂移说明。没有机械零位实测值，不凭猜测用原始DM协议角替代航向。
7. 实车测试应由在场人员进行：两板配套v2、初始静止标定、Pitch完成展开，再逐步检查回中、适度扰动、底盘自转和失联恢复。不要在用户不在场时自主启动车辆。
8. 如用户随后报告仍振荡，优先收集 G 目标/实测航向/世界速度和 C 本地底盘速度/电机目标与反馈，区分外环/速度内环/机械。不要再次盲加单位增益 `-gimbal_gyro`，也不要没数据就改电机Flash参数。

## 11. 给用户汇报时的准确表述

可以说：正常控制链已经重构；延迟模型下旧式发散反例得到验证，新式900组动态模型及真实函数/报文回归通过；两板Debug/Release构建通过；必须两板配套升级v2。

不要说：已实车调好、保证没有任何问题、4310 PID已调好、PowerShell工具功能测试已通过、编译通过证明比赛可用、或已经烧录。

## 12. 2026-12-15 实板诊断历史：启动阻塞已确认（软件处理见第13节）

此节优先于此前“暂无已知编译/回归失败”的阶段性结论：PC/构建仍通过，但用户烧录后报告Yaw不使能。已用CMSIS-DAP只读检查C板，完整Flash加载映像与诊断当时的C Debug固件逐字节相同，CPU持续运行，无停核、无复位、无烧录、无变量写入。

**C IMU启动标定返回0x23（运动错误），imu_ready=0，且运行期没有自动重标定/恢复。** 电机0x13反馈持续、状态0失能、无故障锁存，使能重试tick始终0。两路板间指令持续收到且版本正确；0x100许可1、0x101许可0。因此IMU未就绪导致两板联锁不放行Yaw，是当前已确认阻塞条件。

启动判稳失败究竟来自搬动/振动/瞬态还是门限误拒，现有固件未保存窗口统计，不能静态定论。禁止简单强制ready或绕过联锁。用户明确要求**修复进程必须等其手动确认**，此前直接修改授权不覆盖本次新的限制。

详细证据、旧版地址/字段、原始采样位置与当时修复建议见 `docs/yaw_enable_diagnosis_20261215.md`。诊断结束时仅新增记录、尚未改源码；随后用户已确认软件修改，第13节记录实施结果。烧录/复位仍需另行许可，旧版诊断不能当成新固件实测。

## 13. 2026-12-15 确认后：非阻塞标定/恢复软件已完成，尚未烧录

### 13.1 当前授权和直接结论

用户针对“修改云台板和底盘板的 IMU 标定与恢复逻辑，并完成离线回归和编译，暂不烧录或复位”回复了“确认”。本节工作严格限于两板源码、原生测试、固件编译和文档；**没有连接探针、烧录、复位、停核、写目标变量、使能或启动车辆**，没有写电机 Flash/PID 参数。没有提交、推送、重新暂存或重置任一工程。

旧实板不使能的直接阻塞是 C 启动标定失败后再无恢复路径；旧窗口被拒的物理诱因仍未知。当前完成的是这项软件路径修复，不是声称已在实板恢复使能或消除全部摆动。源码及最终构建检查无已知失败，下一阶段仍是经另行许可后的刷写/实测。

### 13.2 当前实际代码

两板新建、内容相同：

- `Skywalker/Device/Inc/dev_bmi088_yaw.h`：状态、窗口统计、计数、配置和 API。
- `Skywalker/Device/Src/dev_bmi088_yaw.c`：每任务周期一次更新的非阻塞标定/恢复状态机。

两板本阶段修改已有文件：

- `Skywalker/Device/Inc/dev_bmi088.h`：增加待标定 0x24、时序错误 0x25、加热暂停 API。
- `Skywalker/Device/Src/dev_bmi088.c`：新增 `Bmi088HeaterPause()`，PWM 清零但保留启用意图；显式 Disable 调用暂停后撤销启用。旧阻塞标定函数仍保留，不再用于当前双板活动启动路径。
- `Skywalker/Application/Src/app_robot.c`：全局 `g_imu_yaw`；活动初始化只做现有芯片/加热初始化并启动状态机，不再循环三次阻塞标定。G `StandardGimbalImuUpdate()` / C `ChassisImuUpdate()` 无论之前是否 ready 都继续调用状态机并同步 status、ready、angle、rate 与任务 dt。
- G 同文件额外修复：`ChassisTaskLoop()` 在一个保持原 IRQ 屏蔽状态的临界区获取本板就绪和航向；平移旋转与 `field_relative` 位用同一快照，防止 Gimbal 抢占时语义错配。

运行规则：

1. 前提是已有 `Bmi088Init()` 芯片初始化成功；本模块不在周期任务里阻塞重初始化硬件。
2. 初始或读错/间隔异常后先连续正常采样等待200 ms，再开始新窗口；窗口必须同时满足≥200样本且持续≥400 ms。2 ms 周期下第一次成功约在启动状态机后600 ms以上，不承诺精确使能时刻。
3. 逐轴原始角速度极差≤0.05 rad/s、均值绝对值≤0.1 rad/s；与之前数值完全一致。运动窗口拒绝后下一周期开始新窗口，没有三次上限，不丢弃尖峰。只有整窗口通过才提交三轴偏置，失败不覆盖旧值。
4. 偏置统计在原始传感器坐标系中；航向用安装变换后的所选轴与符号。已就绪后不边转动边学零偏。
5. 读错/非有限数据或间隔>20 ms立即撤销 ready、rate置零、保留最后积分角；恢复需要重新等待和收集。重复同一tick不重复采样，uint32 tick回绕受测。
6. 未就绪也继续读取和加热；读数无效时立即暂停加热输出，保留启用意图，读数有效后可继续。显式关闭仍保持关闭。
7. Yaw 原有遥控/Pitch/双方IMU/反馈/驱动故障联锁未取消。恢复时外环捕获当前估计，不追失效前目标；不可观测的缺失实际转角不会补算。
8. CAN布局没有变化，仍为v2；旧v1升级仍要求两板配套。本次是在v2基础上补运行期恢复，两侧都建议更新以具有相同行为。

### 13.3 调试变量及限制

两板均可观察 `g_imu_yaw`：

- `phase`：0等待、1收集、2就绪、3读取/数据故障、4间隔故障。
- `status/ready/rate/angle/samples`：当前状态与采样进度。
- `last_window.samples/duration_ms/mean[3]/range[3]/stddev[3]/reject_reason/reject_axes/accepted`：最近完成或被故障打断的窗口。
- `accepted_windows/rejected_windows/read_errors/timing_errors`：累计计数。
- `reject_reason`：bit0极差、bit1均值、bit2读取、bit3间隔；`reject_axes` bit0..2对应原始三轴。没有部分样本时的连续错误不会抹去最近一份有用窗口报告，需结合当前状态理解历史数据。
- 0x23仍可短暂表示一次运动窗口拒绝；后续收集回到0x24不是异常丢失。0x25表示间隔异常。不要只看一个瞬时status推断已停止工作。

仍需静止标定，极慢匀速与零偏无法只靠陀螺分开；芯片初始初始化失败不由此模块自动复位重配。故障期间若真实转动，丢失的两板共同平移参考无法由重标定恢复；外环重捕获只防止追旧目标，不代表平移参考正确，需要重新对齐或已知偏角。视觉仍默认关闭且未适配验证，不扩展本轮结论。

### 13.4 主机测试：最终15/15通过

G `tests/yaw/` 本阶段新增：

- `stubs/bmi088_runtime_stub.h`、`bmi088_runtime_stub.c`：仅替换HAL/总线、时钟与传感器输入。
- `test_imu_recovery.c`：直接编译真实运行模块，覆盖运动5 s/多于三次失败后放稳恢复、均值/极差拒绝、尖峰、旧偏置保留、就绪后运动不学偏置、读错/长间隔恢复、NaN/Inf、温控暂停/显式关闭、tick回绕/重复、安装变换和轴/符号。
- `test_imu_apps.c`：抽取两板真实更新包装函数，确认之前不就绪也继续采样/加热且能恢复。
- `test_gimbal_publication.c`：抽取真实G发送函数，覆盖8种IMU/反馈状态组合、计算和发送间模拟高优先级状态切换、旧Yaw结果过期与IRQ状态保持。

本阶段修改 `test_calibration.c` 增加真实加热暂停/关闭行为，修改 `CMakeLists.txt` 接入新目标和共享头/源码一致性检查。最终重新配置、构建并运行以下全部15项，通过率100%：

```text
yaw_velocity_dynamics
link_G_real_parser
link_C_real_parser
shared_yaw_header
shared_yaw_source
chassis_task_real_functions
gimbal_task_real_functions
calibration_real_functions
shared_gyro_calibration
imu_recovery_real_functions
imu_apps_real_functions
shared_imu_runtime_header
shared_imu_runtime_source
shared_bmi088_header
gimbal_publication_real_functions
```

最终测试耗时2.25 s，日志 `build/yaw-host/Testing/Temporary/LastTest.log`。保留之前900组模型；本次新增关键恢复和真实调用/抢占路径覆盖，没有用仿真数量代替实板验证。外设仍为mock，不验证SPI/CAN电气、真实中断延迟或电机/机械性能。PowerShell CSV脚本仍只有语法验证，执行策略未绕过。

### 13.5 最终固件与日志

已在G一致性补丁之后再次构建两板Debug/Release；G重新编译链接，C确认无待构建项。原始完整构建及最终增量日志中无编译器warning/error匹配。

| 板卡/配置 | Flash | RAM_D1 |
|---|---:|---:|
| G Debug | 116240 B | 81792 B |
| G Release | 64340 B | 80424 B |
| C Debug | 105104 B | 78304 B |
| C Release | 60840 B | 78296 B |

各自工程日志：

- `build/imu-recovery-debug-build.log`、`build/imu-recovery-release-build.log`：本阶段首次编译，C大小在这里。
- `build/imu-recovery-debug-final.log`、`build/imu-recovery-release-final.log`：最终源码复核构建，G大小在这里，C为`no work to do`。

最终 ELF SHA-256：

```text
G build/Debug/h7_framework.elf
 98e0e7c6937b6bc09874c406caf030cd0fc7598cb389d48acfb3c4111b9e1130
G build/Release/h7_framework.elf
 e46e7366592177c93be6d4954fd4310ca3a9a13beeb765e0a3fba9b33a3ab5f8
C build/Debug/h7_framework.elf
 0a5fa4c8e614bc9de611cd4c9b7e98a37e8616b9405a2bc11a02b8c56ae7974e
C build/Release/h7_framework.elf
 cb2d34e7512ec944ce4c53028b0edb94e589cabfbd5512d7f2a5911789516386
```

两板`git diff --check`无空白错误；LF/CRLF转换提示不是编译警告。协议和验证文档已同步两板；本续接及实测诊断保存在G。已有暂存/未暂存用户改动保持，不自动提交或暂存。

### 13.6 后续行动与实板身份警告

**当前助手未把以上新构建写入板上。** 原实板只读诊断属于旧固件；本地ELF已更新，不能拿新ELF地址解释旧程序的RAM。旧实板完整加载映像散列仍为 `355c0444285ea511470936b33c103ec9e205c66f82a2cbe75ca37a76492d9224`（二进制映像，不是ELF），旧二进制在G `build/c-diagnosis-flash-live.bin`、`build/c-diagnosis-expected-debug.bin`。再次调试前必须核对实际映像与符号。

用户另行明确许可后才可以烧录/复位；有动力使能和整车运动还必须有人现场看护、留出空间。下一步先验证实际“有运动→放稳→ready”及窗口统计，再检查Pitch展开与Yaw零速使能握手，最后逐级做手动操控/外扰/底盘自转。若仍不就绪，用新统计区分读取、时序、极差或均值问题；禁止强制ready或没有证据就放宽阈值。若使能后仍振荡，按第10节采集两板控制/反馈数据，不盲加跨板速度负反馈或改电机Flash。

## 14. 2026-12-15 用户已更新后复核（G板，等待移探针）

用户报告两板已烧录，但Yaw仍失能。此次探针实际在G；已完整验证G为第13节Debug映像，只读观察到G IMU已ready，而C通过持续新鲜0x112仍报告IMU未就绪，另有Pitch Idle/未解锁展开独立阻断许可。尚未修改或强制使能，已请用户把DAP移到C读取具体窗口拒绝原因。完整数据及首组文件误用c前缀的说明见 `docs/yaw_enable_followup_20261215.md`；不要拿这些G快照按C地址解码。第13节“未烧录”仅指助手未执行刷写，不再代表用户没有刷写。

## 15. 用户澄清后：DM4310驱动上电即使能，与运动许可分离

用户明确要求的不是0x101运动许可，而是DM4310进入电机模式的0xFC必要使能帧：不等待IMU/Pitch等评估，上电即使能，只有展开后才可以运动。此要求取代此前“C必须等整车/Yaw许可才发送使能”的设计；本节优先于第3/4/12/13节的旧驱动启动描述。非零速度仍需展开和有效控制条件，真正驱动故障不自动清错。

### 已完成

- 仅修改C生产源码 `Skywalker/Application/Src/app_robot.c`。`ChassisTaskInit()`在FDCAN1初始化后、板间链路与IMU初始化之前，立即向0x203发零速，再发 `FF FF FF FF FF FF FF FC`。首次不等100 ms；使用时间戳回溯确保tick=0也立即发送。
- `ChassisTaskLoop()`最开头独立调用`ChassisYawKeepEnabled()`，无IMU、无DT7、无链路、Pitch未展开或驾驶许可撤销均不阻止使能。未使能/失联时每100 ms重试，健康状态不重复发使能，真实驱动故障仍不自动清除。
- 运动许可仍只作用于速度：未展开、无许可、链路/反馈/测量不可用时关节零速，不作世界零速减底盘速度的补偿。没有强制ready、没有再改标定门限、电机模式或Flash参数。
- G生产源码和CAN v2布局未改，**这次只需更新C板，不需重烧G**。
- C测试改为抽取真实初始化函数并链接真实`dev_dm_motor.c`，验证0x203/8字节实际0xFC报文、先零后使能、tick0首次启动且早于IMU、所有16种命令组合下IMU未就绪仍使能但零速、健康不重复与故障不强启。最终15/15项通过；两仓`git diff --check`通过。

### 构建

C Debug：Flash105104 B / RAM_D1 78304 B；C Release：Flash60864 B / RAM_D1 78296 B。两构建成功；日志：C `build/yaw-poweron-enable-debug.log`、`build/yaw-poweron-enable-release.log`。主机日志：G `build/yaw-poweron-enable-host-config.log`、`build/yaw-poweron-enable-host-build.log`及CTest LastTest.log。最终ELF SHA-256：

```text
C build/Debug/h7_framework.elf
 f11fd421dae9a0b2de3fd2650a76d2e9b31388fd0007b21f23acb825bfd7e946
C build/Release/h7_framework.elf
 35c79cff651a22244eb747873a2d619a1bb632b29a8951b2930180352e6b4960
```

### 实板与权限

DAP现已移至C。修改前只读完整105104字节匹配第13节C Debug；驱动状态0、fault=0、retry_tick=0、target=0，证实是发送入口被挡住。C IMU仍未ready：accepted=0/rejected=1262/read_errors=0/timing_errors=1，最近窗口三轴极差约0.052198/0.054329/0.057524 rad/s，拒绝原因为全轴极差超过0.05；详情见 `docs/yaw_enable_followup_20261215.md`。这不是当前“驱动先使能”改动的前提；运动标定质量仍需后续据数据解决，不能把驱动已使能当作闭环已可运动。

**新C启动使能版本尚未由助手烧录、复位或实际使能验证。** 当前只读阶段探针已退出。鉴于此前明确只允许离线修改/编译，下一步等待用户允许烧录并复位C、让电机零速进入使能并读取状态确认；不操作Pitch展开或任何非零运动，不写目标ready，不清电机故障。没有提交或暂存用户修改。

## 16. 当前：按用户明确要求完成最简直接手动 Yaw（CAN v3）

本节优先于此前全部 v2 控制/标定门槛描述。用户已自行烧录并确认驱动使能正常，但摇杆被 IMU 与私有许可挡住；明确要求上电使能、展开给遥控速、其他状态零速，不加类似门槛。此前多次自动审批阻断和中断不作为完成依据；本次退出自动审批后重新读取两板当前磁盘内容，在当前基础上完成修改，未恢复到HEAD或覆盖其他用户改动。

### 实际已完成的源码

- G 活动航向外环替换为 StandardManualYawRate：100 Hz 发送时直接采集操作速度，唯一机构条件是 Pitch Unfolded，否则零速。删除 g_yaw_control、旧外环配置、yaw_command_valid/tick，不读取双方 IMU 或返回遥测/握手来决定 Yaw。
- 两板 ChassisYawCommand.enable 字段、收包赋值/超时清除以及发送 enable 参数全部删除；ChassisLinkSendYawCommand 只有速度一个参数。没有改名新增同类许可。
- 0x101 改为直接关节 rad/s，C 不减底盘速度。协议升为 v3，byte1=0x30，低半字节保留；其他帧版本同步3。因此本轮必须两板一起更新，不能混用旧版世界速度语义。
- C 活动路径删除 dev_bmi088_yaw 的 include/全局对象/Init/Update调用，不再做等待静止/极差/均值判窗或标定恢复。BMI088只直接读取/加热并供底盘平移坐标使用，任何 IMU 状态都不进入 Yaw 速度条件。
- 保留已经验证的上电零速后0xFC、失能100 ms重试、真实电机故障/反馈超时停车，以及原整车遥控/链路断开停车和物理速度/加速度上限。G上限3 rad/s，C安装符号-1、上限5 rad/s、非零速度斜率40 rad/s²；明确零速立即停，不作底盘补偿。未改电机Flash/PID、Pitch轨迹或四轮PID。
- 本版是直接速度控制，不包含世界航向保持/位置外环/底盘自转抵消；不要将旧900组世界航向模型结论套到当前功能。

### 验证与产物

修改真实函数测试和两板真实解析器测试，当前15/15通过。关键用例是：G双方IMU与返回遥测8种状态均不吞Yaw，所有非展开状态为零；C无许可字段且IMU未就绪/估计dt异常仍能按固定任务周期响应正负操作，零速立即归零；C读明显运动也不等待/提交零偏；通信/真实故障仍停车。原动力学算法测试仅为保留库的回归，不能当作直接模式具有航向保持的证明。

四个固件均构建成功，最终日志无编译器warning/error匹配；git diff --check两仓通过。主机最初有一个已不需要的tick测试变量触发-Werror，移除无用mock后重跑15/15通过，不存在未解决的测试失败。

| 配置 | Flash | RAM_D1 |
|---|---:|---:|
| G Debug | 114616 B | 81760 B |
| G Release | 63420 B | 80392 B |
| C Debug | 102880 B | 78152 B |
| C Release | 59736 B | 78144 B |

各工程日志：build/yaw-direct-v3-debug.log、build/yaw-direct-v3-release.log。G原生测试日志：build/yaw-host/Testing/Temporary/LastTest.log。

```text
G build/Debug/h7_framework.elf
 f69462cf6b31c04a380c736eaf5c3e6eeefe88926a75b099e484adb7df8229b0
G build/Release/h7_framework.elf
 52c407af9239bc628dec341b08e9ac5c164e0519781562820e6bcad338cba19b
C build/Debug/h7_framework.elf
 6ae0ad2252ebbea89ef4a94e583010848d29a862351f05745dce29c354153c11
C build/Release/h7_framework.elf
 4fee2f975ed11c5461c1ebe4b6889ec63850e51b04ac8f222d241f93ac4612bc
G build/Debug/yaw_direct_v3_G.bin
 3272aba2e9ccc16529f498eea099e8ed63fb5f9057ddea824759efaccb92ad26
C build/Debug/yaw_direct_v3_C.bin
 c527fe7b36b973548bf7b1d2a407719cc16fbd0123a4579528686ab97364de22
```

bin起始地址均为0x08000000；ELF自带地址，G/C不得交叉烧录。用户按原Pitch步骤SW1下位解锁→中位展开，完成展开后再测试Yaw；上位还会触发发射相关功能，不用于本轮测试。

当前说明见两板 docs/yaw_direct_control.md；原协议/验证文档顶部已指出v3取代v2，旧内容作为历史保留。**助手本轮没有烧录、复位、连接探针、写目标变量或操作电机；新版本实际操控仍待用户验证，不声称已完成实车验收。** 原有暂存/未暂存修改保留，没有提交、推送或重新暂存。

## 17. 用户确认 Yaw 正常后：仅恢复底盘启动平移

用户明确确认第16节固件的预期Yaw功能正常，但两次上电均出现左摇杆平移无效而拨轮自转正常，其中一次数分钟后恢复。随后特别限定“只是把原来正常的功能修复回去”，因此本轮不采用曾提出的编码器换系，不重做坐标算法，不改已验证Yaw。

根因：G ChassisTaskLoop 中 C IMU可用、G IMU尚未就绪时显式清零vx/vy，而wz照常发送；G标定通过后才停止清零。用真实发送函数加入该启动状态回归，确认修改前断言失败，现象可由软件确定复现，不把硬件排除作为无条件结论。

最小修复仅一个生产文件：G app_robot.c。双方IMU/返回状态可用则保留原R(phi)加C的R(-psi)换算；其他状态保留摇杆值、发送车头系field_relative=false，不再吞平移。坐标数学与标志仍用同一就绪快照。未修改摇杆映射、拨轮、小陀螺、矢量归一化、轮速PID、几何、Yaw、Pitch或协议版本。初始参考对齐/长期漂移以及估计可用后恢复原云台系驾驶的边界仍保留，不宣称本轮重建了坐标系统。

更新真实发送函数测试：8种状态组合均有平移输入；保留两种抢占快照、正常换系、Yaw和停车回归，增加持续未就绪及前后左右/对角归一化。最终15/15通过，G Debug/Release编译通过。G Yaw函数抽取文本改前后逐字节一致；C app_robot.c SHA-256仍为e0973d5585ec1d6eea969fdda7147022412b61c749c68e72f3f4e9e47f42d1e6，C两个ELF散列仍与第16节一致。

**本节恢复补丁只烧G，不需重烧已配套v3的C板。** 以下是本节当时交付的历史文件/散列；后续当前镜像见第20节：

```text
G build/Debug/h7_framework.elf
 d5b63f8477679dbd5632e4bb6e21b562345692015275ceca50dcd0d845d4a4e5
G build/Release/h7_framework.elf
 79d9771c6449d5d4e763a432bab29a2c091ed06d38428e87ae4c50eee095e42b
G build/Debug/chassis_translation_v3_G.bin
 a8fc0a1edc4ea4297dfe2c5c74c609eca1611f78d6f7e7a28fced3354b67c188
```

Debug Flash114568/RAM_D1 81760 B；Release Flash63396/RAM_D1 80392 B。bin地址0x08000000。旧yaw_direct_v3_G.bin保留为更早镜像，不含本节修补；chassis_translation_v3_G.bin保留本节版本，当前新构建请使用第20节镜像。日志为build/chassis-translation-debug.log、build/chassis-translation-release.log；Yaw原文一致性证据为build/chassis-before-g-yaw-functions.h与build/chassis-after-g-yaw-functions.h。详细说明见docs/chassis_translation_repair.md。

本节修改阶段未烧录、复位、连接探针、写目标变量或操作电机；随后用户自行烧录并确认底盘已修好。没有提交、推送、重置或重新暂存用户修改。

## 18. 底盘平移跟随 G 板当前朝向（2026-12-15）

> 历史记录：用户随后实车反馈本节镜像仍表现为依赖 C 方向，且拨轮方向反。本节测试只覆盖注入航向的公式／发送路径，漏掉旧 G 标定 ready 对实际航向来源的影响。**当前修正、测试和烧录文件见第20节，勿再烧本节旧 BIN。** 以下保留当时的实现记录。

用户在确认第17节实车修复有效后，要求底盘移动方向以G板IMU朝向为准，其他部分不动、新代码不与旧逻辑干扰。通过选项确认采用“跟随当前朝向”，不是锁定开机朝向。

本次新增alg_gimbal_translation.h/.c纯函数模块，只处理vx/vy和field_relative。G app_robot.c仅添加头文件，并在ChassisTaskLoop中以模块调用替换原投影/归一化，未叠加另一套换系。有效朝向时G发送R(phi_G)*u，C既有代码执行R(-psi_C)，最终得到R(phi_G-psi_C)*u；当前G前方就是摇杆前方。原正常路径已有这一数学关系，本次提取隔离而非重复旋转。

继续保留第17节回退：IMU或返回状态不足、航向非有限时保留有效摇杆，field_relative=false，按车头系驾驶。已有坐标可用性快照只选坐标系，不作为移动许可，不新增任何Yaw权限、IMU放行检查或等待。Yaw、Pitch、拨轮、自转、遥控映射、发射、任务周期、IMU估计、CAN v3、轮组几何/PID不改。

新增及扩展测试后16/16通过：1,825组原正常路径等价性、每度当前航向扫描、200组实际C ChassisControl和四轮逆解方向、8种就绪/遥测组合、NaN回退、同一快照、Yaw/拨轮/通用使能/小陀螺不干扰。G Debug/Release已重新配置，确认新增.c进入编译并成功链接，日志未发现编译器warning/error。G StandardManualYawRate、StandardPitchYawAllowed、StandardGimbalPitchUpdate抽取文本与本次修改前逐字节一致（build/g-imu-direction-before-control.h及after-control.h）。C app_robot.c及Debug/Release ELF的SHA256仍与第16/17节基线一致。

**本轮只烧G，C无需更新。当前文件/散列：**

```text
G build/Debug/h7_framework.elf
 e9a36f8fe6f6de0f3d4f38d0b5d66d06688217b720d111ce84b03013a2194a20
G build/Release/h7_framework.elf
 8849a63260e553569afb8236701e6b2e2fe4fad1057997a7d43d1e7960892470
G build/Debug/g_imu_direction_v3_G.bin
 18fea660dc24f1e8c2bc6820ec14d31f65d168032ced9b8b1cc651e1d0befb28
```

Debug Flash114848/RAM_D1 81760 B；Release Flash63540/RAM_D1 80392 B；BIN起始0x08000000。旧chassis_translation_v3_G.bin及yaw_direct_v3_G.bin未覆盖，但都不是本轮独立模块镜像。日志为build/g-imu-direction-debug-config.log、debug.log、release-config.log、release.log。完整行为、源码/测试范围、C基线散列、验证步骤见[当前G朝向说明](g_imu_direction_control.md)。

边界：沿用两板共同初始航向参考和原偏置常量（默认0），上电参考需对齐；BMI088陀螺积分不提供绝对罗盘航向，长期相对漂移仍是旧方案边界，本轮没有擅自改传感器估计或加校准权限。

本节镜像随后由用户自行烧录并反馈方向不符；第17节底盘恢复和之前Yaw正常仍是用户已确认事实。第18节不能记为实车验收通过。此节修改阶段未烧录、复位、连接探针、写目标变量或操作电机；未提交、推送、重置或重新暂存用户修改。

## 19. 修正 G 航向实际来源与拨轮方向（2026-12-15）

> 历史版本：用户已确认本节G参考生效，但反馈G航向正方向相反、有漂移。当前安装符号修正及镜像见第20节；本节旧fixed BIN未包含该符号修改。

用户原话：要整车移动方向依赖G板IMU，实际烧录第18节后表现为依赖C板IMU，拨轮旋转方向也反，要求按预期修正。

确认的软件缺口：G平移虽然投影公式正确，但输入还是旧g_imu_yaw.angle，且要求静止标定ready。旧估计器在未通过标定时不积分，G真实转动又可持续拒绝静止窗口，所以有有效G采样也会退回车头系。不能再以“公式等价测试通过”代替实际航向来源验证。

先加入新的真实函数链回归，在修改生产代码前两项均失败：有效G陀螺转90度且旧标定未过时，sent.field_relative断言失败；要求反转后的拨轮用例旧输出+1而期望-1。这些是离线软件复现，不是本轮读到了实车内存。

修正仅G生产代码：
- alg_gimbal_translation.h/.c新增GimbalTranslationHeading/TrackImu。使用本次有效G角速度、实际dt，从首次有效采样开始积分，与旧静止标定ready独立。标定拒绝、通过、重试都不清零该角度。
- G app_robot.c初始化专用状态，在原StandardGimbalImuUpdate完成已有一次读取后更新；发送端原子快照改读translation_heading.angle/available。不改变旧标定器或增加SPI读取、等待、任务、运动许可。
- 仍然由G发R(phi_G)*u、C既有代码转换R(-psi_C)，操作方向由G决定，C只做轮组车体系转换，不能直接删后者。真实读数/坐标信息不足时保留已修复的车头系输入，不清零有效摇杆。
- StandardChassisYawRateCommand仅把-wheel_input改为+wheel_input；Q/E、小陀螺、云台Yaw、死区、比例和限幅不改。

测试18/18通过。新tests/yaw/test_g_imu_direction_pipeline.c把实际Bmi088YawUpdate、G StandardGimbalImuUpdate、G发送、C ChassisControl及四轮逆解串起来，覆盖G标定未过但已转正负90/180度、G空间方向不动仅转C、两板同时转动、稍后标定通过不跳零、读故障回退/一次有效读即恢复；另一个CTest以实际拨轮输入函数检查正负半/满/超量程、死区、Q/E不变和四轮旋转符号。保留原全部投影、直接Yaw、Pitch、协议、IMU测试。没有连接目标板。

G Debug/Release重新配置并编译通过，日志未见编译器warning/error。Debug Flash115208/RAM_D1 81768 B；Release Flash63700/RAM_D1 80400 B。G StandardManualYawRate、StandardPitchYawAllowed、StandardGimbalPitchUpdate抽取文本改前后逐字节一致（build/g-imu-correction-before-control.h与after-control.h）。C app_robot.c及两个ELF的SHA256保持原基线，未改C任何生产代码、协议头或链路源码。

**当前只更新G，C不用重烧。ELF自带地址，BIN起始0x08000000：**

```text
G build/Debug/g_imu_direction_fixed_v3_G.bin
 f0478bbdfad8a1a7353bdfdc8110825254a9022b45afa2183b502328b3d2df83
G build/Debug/h7_framework.elf
 ed82a4f107f0408a206a178c51f30af2b9cede75d14e14730fc0fce1c021e0e7
G build/Release/h7_framework.elf
 ecdea17111ed625db73b4f38c0e79d6ea94193c74b6e045815fb68caa8d12e0f
```

旧g_imu_direction_v3_G.bin保留为第18节用户反馈有问题的镜像，没有覆盖；不要混用。日志为build/g-imu-correction-debug-config.log、debug.log、release-config.log、release.log。完整现行说明与C基线散列见[当前G朝向修正说明](g_imu_direction_control.md)。

边界：本节保留原两板共同初始航向参考、安装轴/符号和偏置常量；长期积分漂移、缺失采样期间无法观测的转动并未解决。随后用户自行烧录并确认G参考已生效，但发现航向正方向相反、有漂移，要求第20节只修符号、漂移仅给方案。不能把这次反馈记成第19节全部方向已经验收。此节修改阶段未烧录、复位、连接探针、写目标变量或操作电机；未提交、推送、重置或重新暂存用户修改。

## 20. G 航向安装符号反转，漂移只给方案（2026-12-15）

用户实车确认确实以G板IMU为参考，但要求倒转G航向坐标正方向。用户同时反馈物理正方向与估计方向偏差，并指出臂的科里奥利效应是影响之一；因物理参数难准确测量，明确要求本轮不修漂移，只提供思路方案。

**本轮唯一生产代码变化：** G app_robot.c:90 的 kStandardGimbalYawWorldRotationSign 从+1.0f改为-1.0f，旁边两行注释更新。完整app_robot.c改前后diff确认没有其他生产变更。没有改C、陀螺积分、旧标定、零偏、初始偏置、滤波、拨轮、Yaw/Pitch、协议或任务周期。

回归更新：真实G发送和原始采样→C四轮链路使用当前安装符号，验证原始G累计+90度投影为-90度、原始-90投影为+90度及独立/共同转动。测试不再各自硬编码符号，CMake从实际G app_robot.c提取该常量生成测试头，防止测试与固件符号脱节。18/18通过，G Debug/Release编译通过且无编译器warning/error；体积仍为Debug Flash115208/RAM_D1 81768 B，Release Flash63700/RAM_D1 80400 B。

StandardChassisYawRateCommand、StandardManualYawRate、StandardPitchYawAllowed、StandardGimbalPitchUpdate、StandardGimbalImuUpdate抽取文本改前后逐字节一致，证据build/g-imu-handedness-before-control.h及after-control.h。完整修改前快照为build/g-imu-handedness-before-app_robot.c。alg_gimbal_translation.c SHA256仍为9e9bd3ffce7e0f6fcb09edfb5f48543118362e18e680d9188269f90315ec94f3，dev_bmi088_yaw.c仍为e1a84fa8e252741d3de2ff21bb473058915ffc328f65fe46e83bfeb2944756e7；C app_robot.c及Debug/Release ELF仍与第16/19节基线一致。因此不能宣称本轮已修复漂移。

**当前只更新G，BIN起始0x08000000：**

```text
G build/Debug/g_imu_direction_sign_v3_G.bin
 7d6413b00ebf7ee211b7150cde41b7b007309a52ab6af753b095a137785e9374
G build/Debug/h7_framework.elf
 ec38835e77466567af7f2098bda28e38b6fabc31647c5b5a086e07ad1f6fbacd
G build/Release/h7_framework.elf
 f03ca09b1c74c1b579872d3f592fe9977f5b6a65804ba4c822a8faf65af69c88
```

旧g_imu_direction_fixed_v3_G.bin保留第19节版本，不含安装符号反转；其散列仍为f0478bbdfad8a1a7353bdfdc8110825254a9022b45afa2183b502328b3d2df83。日志为build/g-imu-handedness-debug-config.log、debug.log、release-config.log、release.log。[当前说明](g_imu_direction_control.md)已更新。

漂移只分析，详见[g_imu_drift_analysis_plan.md](g_imu_drift_analysis_plan.md)：当前G/C均以本体Z陀螺积分作为平移航向，因此需分别检查初始对齐、相对零偏/温漂、倾斜时本体Z不等于水平yaw、采样时序与动态影响。臂测点的科里奥利线加速度不可直接从角速度读数相减；当前路径没有加计航向融合，不能直接断言该融合被动态加速度拉偏。后续优先评估关节编码器/正运动学约束两板相对航向及三维姿态，再按CAD/日志辨识几何外参进行完整测点加速度补偿；纯运动学补偿通常不需要质量/惯量，方向FK一般也不需要杆长。以上均未接入，也没有恢复C标定等待或任何运动许可。

随后用户实车确认本节符号正确，并要求第21节反转遥控左右、再逆时针90度对齐操作轴。本节修改阶段未烧录、复位、连接探针、写目标变量或操作电机；未提交、推送、重置或重新暂存用户修改。



## 21. 遥控横向反转后，平移轴逆时针90度（2026-12-15）

用户确认第20节“这回对了”，但遥控左右相反，要求先反转左右，再将坐标系逆时针转90度，因为之前前推实际向右。保留已经实车确认的G航向符号，不再调整它。

本轮只有G app_robot.c的两处生产表达式变化：横向遥控项+Rc(ch2)改为-Rc(ch2)，键盘A/D不额外反号；随后将传入GimbalTranslationFromImu的(vx_gimbal,vy_gimbal)改为(-vy_gimbal,vx_gimbal)，即对修正后的平移向量应用R(+90)。正常IMU换系及启动/缺样时车头系回退都使用同一轴对齐结果。纯遥控两步合成等效为(Rc(ch2),-Rc(ch3))，顺序是先反射后旋转。

G航向安装符号仍-1、初始偏置仍0；拨轮、Q/E、小陀螺、Yaw/Pitch、积分/漂移、C源码/固件、协议、PID和任务周期均未修改。完整生产文件diff只显示上述两处及两行注释；拨轮/手动Yaw/Pitch/IMU更新函数抽取文本前后完全相同（build/g-axes-before-control.h及after-control.h）。C app_robot.c和Debug/Release ELF散列保持第20节基线。

19/19回归通过，G Debug/Release编译通过，无编译器warning/error。新增operator_axes_real_mapping以9组遥控向量×3个G航向×4个C航向共108组实际发送函数到真实C四轮换算，检查反射/旋转顺序、四向、对角归一化及G参考不被C转动替代。保留同快照、启动回退、标定未过仍跟随、故障后恢复、拨轮、Yaw/Pitch、协议与IMU测试；键盘项只接受公共90度旋转，不额外反转A/D。

**当前只烧G，BIN起始0x08000000：**

```text
G build/Debug/g_imu_axes_v3_G.bin
 e3f132095805b85454e964e5c4ef7e483f967cb8b9aec3c8ef7226906eb391f1
G build/Debug/h7_framework.elf
 5c2a06d765a568f4ce35591a0be782e4e3ad2c36899264c102b831ea64128318
G build/Release/h7_framework.elf
 1c5366f3bcc390ab53f4d231373ed70c91d382f735c0897ce50e0e4c4fe3c782
```

Debug Flash115216/RAM_D1 81768 B，Release Flash63700/RAM_D1 80400 B。日志为build/g-axes-debug-config.log、debug.log、release-config.log、release.log。旧g_imu_direction_sign_v3_G.bin保留第20节符号版本，不含本次轴校准。详细说明见[g_imu_axis_alignment.md](g_imu_axis_alignment.md)。

新轴校准镜像尚待用户实车验证；未烧录、复位、连接探针、写目标变量或操作电机；未提交、推送、重置或重新暂存用户修改。漂移按既有要求不修。

## 22. 整车与云台同步转动 a、空间平移约 2a 的诊断（2026-12-15）

用户报告：初始前推方向设0，云台与底盘无相对运动、同步转动a后，再前推的空间移动方向约为2a，且同向。用户怀疑C把应抵消的航向叠加。

本轮仅源码核对与离线诊断，尚未取得实车角度/角速度读数，不改任何生产符号或矩阵。当前源码G发送R(phi_G)，C使用R(-psi_C)（C app_robot.c:428-437），并非静态公式把减号写成加号；实际问题仍可能是角度输入、量程/安装轴、标志/固件路径不匹配。

关键区分：用户描述的是相对初始的空间方向2a，不是车体系输出额外转2a。若G单独转动时空间响应确为1:1、初始参考一致、采用统一方向约定，则世界方向增量为a+(Delta phi_G-Delta psi_C)。同步转动时Delta phi_G约a，因此：C补偿角约a -> 世界约a；C角约0/补偿缺失 -> 约2a；C有效补偿反号约-a -> 通常约3a。不能仅凭2a就直接把C旋转矩阵翻号。G响应比例未核实时，这也不是唯一故障定位结论。

新增测试rigid_corotation_diagnostics：把真实G StandardGimbalImuUpdate/Bmi088YawUpdate和真实C ChassisImuUpdate（各自独立传感器状态）接到实际G发送与C四轮控制；从生产源码提取C使用的陀螺轴和符号。正负15/30/60/90度×正常、C零读数、C反号三种显式传感器假设共24例，验证上述a/2a/3a结果。20/20回归通过。测试中的角速度是仿真假设，不是实车采样，也不能证明C实际是哪种情况。

发现原整链回归在C四轮换算时直接注入了C航向，没有同时串起实车C传感器对应的读数条件；本轮补足实际C积分函数链，但硬件安装轴/符号仍需实测。

下一步应只读核对C g_chassis_app.yaw_angle、g_bmi088.corrected_gyro[0..2]、g_chassis_command.field_relative，并与G投影后的航向增量比较。C目前固定读取传感器2轴、安装矩阵初始化为单位阵；读取成功不代表该轴就是实车竖直转轴。0x112.angle是Yaw电机角，不是C IMU航向，同转时关节角不变是正常的。若C角近0且其他gyro轴明显变化，再修安装轴；若等幅反号再修方向；若角度正确而换算未执行，再核对报文标志及板上固件。

build/co-rotation-production.sha256核对G/C生产源码、平移算法、两板Debug/Release ELF全部未变。本轮未生成新烧录镜像，不需为这些离线测试重烧板子；第21节映射、G安装符号-1、拨轮、Yaw/Pitch和漂移策略原样保留。未连接探针、烧录、复位、写目标变量或操作电机；未提交、推送、重置或重新暂存用户修改。

## 23. C 实板同转读取，待 G 对比（2026-12-15）

用户已接DAP到C板并授权只读检查，配合整车与云台同步转动。先保持静止读取固件与基线；C Flash102880字节与本地Debug加载映像完全相同（c527fe7b36b973548bf7b1d2a407719cc16fbd0123a4579528686ab97364de22），变量地址用匹配ELF解析。未halt/reset/program/写目标内存；读前后DHCSR=0x01010001，CPU处于运行态。

第一段未捕到清晰动作，不用于旋转符号判断。第二段经明确开始指令，用户整体逆时针约90度并回复已停住：C转动窗航向增加约+97.257度，离线按静止斜率去除窗口漂移后约+96.342度；Z角速度积分约+96.390度。900样本/107.586秒，IMU读取错误0、field_relative关闭0、平移非零0，拨轮旋转非零19样本。末10秒静止斜率约+0.21361度/秒，作为独立静止偏移记录，不修漂移。

因此C并非没有角度响应、转换标志也并未关闭。下一步需把DAP移G，保持供电和姿态，读G投影后航向在整体转动中的增量是否与C同号等幅；尚未得到G实板数据，不可提前断言C反号或G反号。无需用户单独转底盘，也不需要推平移杆。

详见[实板只读诊断记录](co_rotation_live_diagnosis.md)。C原始证据在build/c-co-rotation-live；G地址和预期镜像仅离线准备于build/g-co-rotation-live。仍未修改生产代码、烧录、复位、写目标变量或操作电机；没有新固件，不要为本轮诊断重烧。

## 24. 2026-12-16 G 板 IMU 手性实板标定与符号修正

DAP 接 G 板，OpenOCD 只读采集（DHCSR 前后 `0x01010001`，无 halt/reset/写）。固件核对为第21节 `g_imu_axes_v3_G.bin`（SHA256 `e3f132095805b85454e964e5c4ef7e483f967cb8b9aec3c8ef7226906eb391f1`）。

- 静态 59.37 s（450 点）：温度 38.1–43.6 °C；已存零偏 `(+0.004844, +0.001351, -0.000572) rad/s`；`g_imu_yaw.angle`/`translation_heading` 漂移约 `+0.67°`（`0.009°/s`）；静态姿态 roll ≈ -0.19°、pitch ≈ +3.08°；采样噪声较大（10 Hz Z 轴 std ≈ 0.010 rad/s），标定窗口成功 1 次/拒绝 163 次但全程 ready。
- 整车转动 90.2 s 采集（2000 点）：逆时针段 `g_imu_yaw.angle` +1.4478 rad（+82.95°），`translation_heading.angle` +1.4480 rad（+82.96°），`corrected_gyro[2]` 积分 +1.4486 rad（+83.0°）；X 轴耦合约 -4.4°（与静态 pitch 3.08° 吻合），Y 轴约 0；转回段约 -91°。
- 结论：G 原始 Z 陀螺在物理逆时针时为正，与 C 板实测（同转逆时针约 +97°，轴 2、符号 +1）同手性；原 `kStandardGimbalYawWorldRotationSign=-1` 把 G 的 +83° 投影成 -83°，与 C 叠成同转 2a。测试里“G 原始陀螺与 C 相反”的假设也与实车不符。
- 修改：仅 G `app_robot.c` 该常量 `-1.0f → +1.0f` 及注释；同步修正 `tests/yaw/test_g_imu_direction_pipeline.c` 与 `tests/yaw/test_gimbal_publication.c` 的 G 原始陀螺注入/投影期望。未改 C 源码、协议、拨轮、操作轴映射、Yaw/Pitch 控制。
- 验证：`build/yaw-host` 20/20 通过；G Debug/Release 重新编译通过（Debug Flash 115216 B / RAM_D1 81768 B；Release Flash 63700 B / RAM_D1 80400 B）。C 板无需重烧。
- 待办：烧录新 G 固件做同转 1a 和单转云台跟随验证；之后恢复 C 板非阻塞零偏标定、依据不同 pitch 姿态实测决定 G 板 3° 倾角是否需水平航向投影。本阶段未烧录、未写目标内存、未操作车辆电机；证据见 `build/g-co-rotation-live/`，说明见 [IMU 手性标定记录](imu_sign_calibration.md)。
