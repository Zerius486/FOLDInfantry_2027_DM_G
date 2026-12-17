# 底盘平移跟随 G 板当前朝向

> **已由 2026-12-16 第24节标定更新：实板测量确认 G 原始 Z 陀螺与 C 同为俯视逆时针正，`kStandardGimbalYawWorldRotationSign` 已改为 `+1`（原 -1 与 C 叠成 2a）；以下第19–21节符号/镜像记录为历史，当前结论见 [IMU 手性标定记录](imu_sign_calibration.md)。**

更新：2026-12-15，**最新第21节：遥控左右反转后，平移向量逆时针90度对齐**。

**当前仅烧 G 板，使用 `build/Debug/g_imu_axes_v3_G.bin`。操作顺序、19项验证与当前散列详见[平移操作轴对齐](g_imu_axis_alignment.md)。**

用户已实车确认第20节 IMU 航向符号正确；第21节仅调整遥控横向项和固定平移轴旋转，G IMU符号仍为-1，拨轮、Yaw／Pitch、积分、C固件不变。漂移继续按要求不修。

> 以下主体保留第19／20节的原理、测试与历史交付记录。现行轴变换及烧录镜像以[第21节说明](g_imu_axis_alignment.md)为准；旧 sign／fixed 镜像不含本轮操作轴修正。

## 1. 要达到的效果

操作向量以 **G 板／云台当前朝向** 为参考，不固定在开机朝向，也不以 C 板当前前方代替 G 板前方：

- 只转 G 板：前推方向随 G 板当前前方改变。
- 保持 G 板空间朝向不变、只转底盘：前推在空间中的方向仍指向 G 板前方，不随 C 板车头改变。
- 拨轮旋转：相对用户反馈反向的上一版，反转拨轮自身输入符号。
- Yaw／Pitch、Q／E、小陀螺、发射、遥控停车、任务周期和轮组控制均不因这次平移修正而改变。

## 2. 第19节背景：航向来源的软件缺口

上一版虽然把投影公式拆成独立函数，但航向仍取自旧 `g_imu_yaw.angle`，并要求旧静止标定 `ready`。

旧标定器在未通过静止窗口时不积分该角度；真实 G 板转动本身又会使静止窗口拒绝。于是即便 IMU 有连续有效读数，平移也可能长期回退为车头系。之前只向投影函数注入角度的测试，没有覆盖“真实角速度正在转动、标定尚未通过”的数据来源问题。

本次先增加真实链路回归，在旧代码上确认失败：

1. 有效 G 陀螺采样累计 +90°、静止标定仍未通过时，发送端未采用 G 朝向，`sent.field_relative` 断言失败。
2. 真实拨轮输入经发送函数后的符号不符合本次要求的反向修正，旧值 `+1`、期望 `-1` 的用例失败。

这证明了相应软件路径的缺口；不把离线模拟等同于已读取实车 IMU 或已完成实车验收。

## 3. 保留的第19节修正与第20节安装符号修正

### G 板独立的连续平移航向

`alg_gimbal_translation.h/.c` 增加 `GimbalTranslationHeading` 和 `GimbalTranslationTrackImu()`：

- 从 G 板本次有效陀螺采样开始积分，不等待静止标定通过。
- 使用已有安装修正后的 G 陀螺数据、原 Z 轴／符号和实际任务 dt。
- 不在标定通过、拒绝或重试时清零航向，避免稍后突然回到初始方向。
- 真实读取／已有采样时序故障时保持累计角度，保留车头系可驾驶回退；下一次有效采样即可恢复朝向跟随，不再等另一个标定窗口。
- 不改变旧标定器、偏置学习规则、恒温逻辑和诊断字段。

G 的 `StandardGimbalImuUpdate()` 在现有一次传感器读取之后更新这一专用状态，没有增加第二次 SPI 读取、等待或任务。

G 发送任务以同一个原子快照读取 `g_standard.gimbal.translation_heading.angle` 与 `.available`，不再用旧 `g_standard.gimbal.imu_ready`／`.yaw_angle` 选择平移方向。

### C 板只负责车体系换算，不定义操作方向

仍复用现有协议和 C 板转换，不叠加另一套旋转：

```text
u：以 G 板当前前方、左方为轴的操作向量
G：u_field = R(phi_G) * u
C：u_body  = R(-psi_C) * u_field
最终：u_body = R(phi_G - psi_C) * u
```

此处 phi_G 是应用安装方向后的航向：**当前 phi_G = -theta_G + 0**，theta_G 为 G 连续积分的原值。第20节仅把 `kStandardGimbalYawWorldRotationSign` 从 +1 改为 -1，不修改原始积分值、C 方向或摇杆轴。

C 板的航向是轮组坐标转换量，不是操作前方参考。不能简单删掉 `R(-psi_C)`：轮子安装在底盘上，删掉它会在底盘转动时再次使实际空间方向跟着车头跑。

例如前推，角度使用原共同初始参考、左转为正：

| G 朝向 | C 朝向 | 车体系输出 | 实际空间方向 |
| --- | --- | --- | --- |
| 0° | 0° | 车头前方 | G 当前前方 |
| 90° | 0° | 车头左方 | G 当前前方 |
| 90° | 90° | 车头前方 | G 当前前方 |
| 0° | 90° | 车头右方 | G 当前前方 |

只有真正缺少有效采样／坐标转换信息时才保留上一轮已验证的车头系回退，不清零有效平移摇杆。这些字段只选择坐标系，不是运动许可。

### 拨轮只反转一个输入项

`StandardChassisYawRateCommand()`：

```text
原：-wheel_input - Q + E
现： wheel_input - Q + E
```

未反转云台 Yaw、四轮整体方向、Q／E 或小陀螺偏置；死区、限幅和速度比例保留。

## 4. 未修改范围与一致性证据

第19节累计修改范围是 G 平移模块及 `app_robot.c` 中的专用状态、跟踪和拨轮项。**第20节相对上版只修改 G app_robot.c:90 的投影安装符号及两行注释；完整源文件前后 diff 无其他生产代码变化。** 漂移估计代码没有变化。

- C 板生产源码、Debug／Release ELF 均未修改。
- `app_chassis_link.h/.c`、CAN v3 格式及字段没有改动。
- G 旧 IMU 标定／恢复模块没有改动；没有放宽阈值或新增校准步骤。
- Yaw 上电使能、展开时遥控速度／其他状态零速、Pitch 折叠状态机、发射和底盘 PID 均未修改。
- G 的 `StandardChassisYawRateCommand`、`StandardManualYawRate`、`StandardPitchYawAllowed`、`StandardGimbalPitchUpdate`、`StandardGimbalImuUpdate` 抽取文本与第20节修改前逐字节一致：`build/g-imu-handedness-before-control.h`、`build/g-imu-handedness-after-control.h`。平移算法及旧 IMU 模块 SHA256、C 源码和 ELF 散列也保持不变。

## 5. 验证结果

**18/18 CTest 通过**，原有测试保留。第20节的真实发送／采样测试直接从 G 生产源码提取安装符号，不再复制一个测试常量；明确验证原始 G 累计 +90° 投影为 -90°，原始 -90° 投影为 +90°，拨轮方向保持上版修正。生产函数链路：

```text
原始 G 陀螺采样
 -> 真实 Bmi088YawUpdate / StandardGimbalImuUpdate
 -> 真实 G ChassisTaskLoop
 -> 真实 C ChassisControl
 -> 四轮目标反解为空间平移／旋转
```

传感器总线、时钟和电流环外设使用测试替身，不接触目标板。

新增覆盖：标定持续未通过时 G 已转正负90°／180°、保持 G 方向仅改变 C 朝向、两板同时改变方向、之后标定通过不清零、读取故障回退及一拍恢复。拨轮测试直接使用实际输入函数，覆盖正负半量程／满量程／超量程／死区，并检查 Q／E 不变、最终四轮旋转符号及 Yaw 指令不受影响。

保留 1,825 组投影等价性、200 组 G/C 角度组合与实际轮组换算、8 种采样／遥测可用性组合、快照抢占、非有限值、直接 Yaw、Pitch、协议和 IMU 回归。

G Debug／Release 重新配置并编译通过，日志未发现编译器 warning/error：

| G 配置 | Flash | RAM_D1 |
| --- | ---: | ---: |
| Debug | 115208 B | 81768 B |
| Release | 63700 B | 80400 B |

本轮日志为 `build/g-imu-handedness-debug-config.log`、`build/g-imu-handedness-debug.log`、`build/g-imu-handedness-release-config.log`、`build/g-imu-handedness-release.log`；旧 correction 前缀日志保留第19节记录。

## 6. 第20节历史镜像（现行见轴对齐说明）

**只烧 G 板。BIN 起始地址 0x08000000；ELF 自带加载地址。**

```text
G build/Debug/g_imu_direction_sign_v3_G.bin
  SHA256 7d6413b00ebf7ee211b7150cde41b7b007309a52ab6af753b095a137785e9374
G build/Debug/h7_framework.elf
  SHA256 ec38835e77466567af7f2098bda28e38b6fabc31647c5b5a086e07ad1f6fbacd
G build/Release/h7_framework.elf
  SHA256 f03ca09b1c74c1b579872d3f592fe9977f5b6a65804ba4c822a8faf65af69c88
```

旧 `g_imu_direction_fixed_v3_G.bin`（SHA256 `f0478bbdfad8a1a7353bdfdc8110825254a9022b45afa2183b502328b3d2df83`）保留第19节版本，用户已确认 G 参考生效，但它不含本次安装符号反转。更早的 `g_imu_direction_v3_G.bin` 为第18节版本，`chassis_translation_v3_G.bin` 为启动平移恢复版本；它们都不是本轮镜像。

C 板继续使用原 CAN v3 固件，本次复核基线不变：

```text
C Skywalker/Application/Src/app_robot.c
  SHA256 e0973d5585ec1d6eea969fdda7147022412b61c749c68e72f3f4e9e47f42d1e6
C build/Debug/h7_framework.elf
  SHA256 6ae0ad2252ebbea89ef4a94e583010848d29a862351f05745dce29c354153c11
C build/Release/h7_framework.elf
  SHA256 4fee2f975ed11c5461c1ebe4b6889ec63850e51b04ac8f222d241f93ac4612bc
```

## 7. 边界和待验证项

沿用两板共同初始参考、陀螺安装轴和零偏置常量；本轮只把 G 投影安装符号置为 -1，没有增加自动对齐。BMI088 陀螺积分不是绝对罗盘，长期相对漂移、倾斜时的三维投影误差、失去采样期间不可观测的转动等，按用户要求先不修。分析和分阶段方案见 [漂移后续方案](g_imu_drift_analysis_plan.md)。

待用户低速验证新符号是否与物理前方一致，并确认拨轮／Yaw／Pitch 保持原行为；不能把本次符号翻转称为漂移修复。

本次没有烧录、复位、连接探针、写目标变量或操作电机。未提交、推送、重置或重新暂存用户已有修改。
