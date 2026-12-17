# 底盘平移恢复补丁

日期：2026-12-15。用户已验证上一版 Yaw 正常，本轮仅恢复原底盘功能，不引入新的控制方案。**只更新 G 板，C 板保留已经烧录的 CAN v3 固件。**

> 后续状态：用户已实车确认本恢复补丁有效。随后按用户要求将当前 G 板朝向平移投影提取为独立模块，保留这里的启动回退。**最新镜像见 [G IMU 朝向平移说明](g_imu_direction_control.md)**；本页散列是当时的恢复补丁记录，不是后续构建的 ELF 散列。

## 原因与最小修改

原 G 发送函数在 C IMU 可用而 G IMU 未就绪时，把 vx/vy 直接清零，但 wz 不受影响。这能复现“左摇杆无效，拨轮仍能自转”；G 标定偶然通过后平移才恢复。缺少新鲜返回遥测时原代码也会清零平移。

本轮只修改 G 的 ChassisTaskLoop：

- IMU/返回状态不足以做原换系时，保留摇杆 vx/vy，field_relative=false，按车头系发送。
- 双方 IMU 和返回状态可用时，沿用原 R(phi)/R(-psi) 换算，仍用同一快照决定数学变换和坐标标志。
- 原摇杆通道/方向、拨轮、小陀螺、矢量归一化、遥控失联停车、轮速 PID/几何、Pitch 和 Yaw 直接控制均未改。
- 不采用此前讨论过的编码器换系，不新增参考系状态机或运行门槛。

这是恢复输入的最小修补，不重做原坐标算法。初始化阶段按车头驾驶；估计可用后恢复原云台相对驾驶。原上电对齐/已知偏角以及双陀螺长期漂移边界仍保留，本轮不声称解决它们。

## 验证

先在旧源码的真实发送函数测试中加入“C就绪、G未就绪、半杆前进应仍有0.5输入”的回归，确认断言失败。修改分支后，全部15项CTest通过。新增覆盖8种IMU/返回状态组合、持续未就绪、前后左右和对角线归一化；原正常换系与抢占快照测试保留。

G Debug/Release 构建成功。G Yaw 两个函数 StandardManualYawRate/StandardPitchYawAllowed 在改前后抽取文本逐字节一致。C源码及Debug/Release ELF散列与已验证的上一版完全相同；本轮无需刷C。

## 烧录文件

- G 当前 Debug ELF：[h7_framework.elf](../build/Debug/h7_framework.elf)。
- G 本次 BIN：[chassis_translation_v3_G.bin](../build/Debug/chassis_translation_v3_G.bin)，起始地址0x08000000。
- 旧 yaw_direct_v3_G.bin 保留为上一轮镜像，不含本次平移恢复补丁；不要误用。

```text
G Debug ELF   d5b63f8477679dbd5632e4bb6e21b562345692015275ceca50dcd0d845d4a4e5
G Release ELF 79d9771c6449d5d4e763a432bab29a2c091ed06d38428e87ae4c50eee095e42b
G 本次 BIN    a8fc0a1edc4ea4297dfe2c5c74c609eca1611f78d6f7e7a28fced3354b67c188
C Debug ELF   6ae0ad2252ebbea89ef4a94e583010848d29a862351f05745dce29c354153c11
C Release ELF 4fee2f975ed11c5461c1ebe4b6889ec63850e51b04ac8f222d241f93ac4612bc
```

G Debug Flash114568/RAM_D1 81760 B；Release Flash63396/RAM_D1 80392 B。日志为 G build/chassis-translation-debug.log、build/chassis-translation-release.log；测试日志为 build/yaw-host/Testing/Temporary/LastTest.log。G Yaw一致性证据为 build/chassis-before-g-yaw-functions.h 和 build/chassis-after-g-yaw-functions.h。

助手未烧录、复位、连接探针或操作实车；实车恢复效果待用户验证。用户原有暂存/未暂存修改保留，未提交或重新暂存。
