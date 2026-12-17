# G 板平移操作轴对齐

> **已由 2026-12-16 第24节标定更新：G 原始 Z 陀螺经实板测量与 C 同为俯视逆时针正，`kStandardGimbalYawWorldRotationSign` 已由 `-1` 改为 `+1`；本文记录的 -1 符号和旧镜像为历史版本，当前状态见 [IMU 手性标定记录](imu_sign_calibration.md) 与 checkpoint 第24节。**

日期：2026-12-15，Checkpoint 第21节。**仅更新 G 板。**

用户已实车确认第20节 G 航向符号正确，本轮要求依次执行：先反转遥控器左右，再把平移坐标逆时针旋转90度，因为之前前推实际上向右。

## 修改与顺序

生产代码只修改 [G ChassisTaskLoop](../Skywalker/Application/Src/app_robot.c#L1677) 的两处数值表达式：

1. 遥控横向项由 `+Rc(ch2)` 改为 `-Rc(ch2)`；键盘 A/D 不额外反号。
2. 对已修正的平移输入应用固定 `R(+90°)`：`(vx, vy) -> (-vy, vx)`，再进入原 G IMU 投影。

```text
遥控平移：u = (-Rc(ch3), +Rc(ch2))
先反转左右：u1 = diag(1, -1) * u
再逆时针90°：u2 = R(+90°) * u1
纯遥控合成结果：u2 = (Rc(ch2), -Rc(ch3))

朝向可用：C 车体系指令 = R(-psi_C) * R(phi_G) * u2
朝向不可用：保留 u2，按已有车头系回退驾驶，不吞掉摇杆
```

固定旋转放在 IMU 换系之前，故正常跟随与启动／读取故障回退都采用相同操作轴对齐。旋转和反射不改变向量长度，原有归一化及速度量程保留。

G 航向安装符号仍为 `-1`，初始偏置仍为0；没有再次翻转 IMU、拨轮、Q/E、小陀螺、云台 Yaw 或 Pitch。未修改积分／漂移算法、C 板、协议、PID 或任务周期；漂移继续只保留[分析方案](g_imu_drift_analysis_plan.md)。

## 验证

- **19/19 CTest 通过**，G Debug／Release 编译通过，构建日志无编译器 warning/error。
- 新增 `operator_axes_real_mapping`：9组遥控向量（四向、四个对角、零输入）×3个G航向×4个C航向，**108组真实发送函数到实际C轮组换算**，验证先反转后旋转的顺序。
- 保留真实G采样链路、标定未通过仍跟随、标定通过不跳零、读取故障回退、同快照、拨轮、直接Yaw、Pitch、协议和IMU测试；另检查键盘项仅随公共坐标旋转，不额外反转A/D。
- 完整生产源码改前后diff只包含上述两处表达式及说明注释。拨轮、手动Yaw、Pitch和G IMU更新函数抽取文本前后逐字节一致，证据为 `build/g-axes-before-control.h`、`build/g-axes-after-control.h`。
- C app_robot.c和两个ELF散列仍与第20节基线一致。

Debug Flash115216 B／RAM_D1 81768 B；Release Flash63700 B／RAM_D1 80400 B。日志为 `build/g-axes-debug-config.log`、`build/g-axes-debug.log`、`build/g-axes-release-config.log`、`build/g-axes-release.log`。

## 当前镜像

**只烧 G 板。BIN 起始地址 0x08000000；ELF 自带加载地址。**

```text
G build/Debug/g_imu_axes_v3_G.bin
 SHA256 e3f132095805b85454e964e5c4ef7e483f967cb8b9aec3c8ef7226906eb391f1
G build/Debug/h7_framework.elf
 SHA256 5c2a06d765a568f4ce35591a0be782e4e3ad2c36899264c102b831ea64128318
G build/Release/h7_framework.elf
 SHA256 1c5366f3bcc390ab53f4d231373ed70c91d382f735c0897ce50e0e4c4fe3c782
```

旧 `g_imu_direction_sign_v3_G.bin` 保留第20节版本，不包含本轮操作轴校准。不要将其与当前 axes 镜像混用。

本轮镜像尚待用户低速实车验证；未烧录、复位、连接探针、写目标变量或操作电机。未提交、推送、重置或重新暂存用户已有修改。
