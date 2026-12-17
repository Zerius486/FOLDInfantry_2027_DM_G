# G 板 IMU 手性与静态基线标定（2026-12-16）

G 板固件：CAN v3 第21节镜像（`build/Debug/g_imu_axes_v3_G.bin`，SHA256 `e3f132095805b85454e964e5c4ef7e483f967cb8b9aec3c8ef7226906eb391f1`）。
校准阶段 DAP（CMSIS-DAP）接 G 板，全部采样为 OpenOCD 只读，无 halt/reset/写目标；DHCSR 前后均为 `0x01010001`。
证据文件在 `build/g-co-rotation-live/`：`static.log`、`rotation-ccw-cw-3.log`、采集/解析脚本及原始日志。

## 1. 静态零偏与噪声基线

条件：整车静止、正常供电，采样 59.37 s（450 点，约 10 Hz）。

- 温度：38.1–43.6 °C，均值约 40.6 °C；加热控温在运行。
- 原始陀螺均值：X `+4.07 LSB`、Y `+0.94 LSB`、Z `-0.72 LSB`（1 LSB ≈ 0.001065 rad/s）；
- 当时已生效零偏：`(+0.004844, +0.001351, -0.000572) rad/s`；
- Z 轴扣除零偏后的残差约 `-0.0002 rad/s`（约 `-0.011°/s`）；
- 实际积分航向 `g_imu_yaw.angle` 与 `translation_heading.angle` 在 59 s 内均漂移约 `+0.67°`（约 `+0.009°/s`）；
- 采样噪声较大：10 Hz 取样 Z 轴标准差约 `0.010 rad/s ≈ 0.6°/s`，`g_imu_yaw` 本段成功窗口 1 次、拒绝 163 次（已 ready，积分不受影响）；可能与板/臂轻微振动或传感器本底噪声有关，后续可视需要处理；
- 静态重力估计姿态：roll ≈ `-0.19°`，pitch ≈ `+3.08°`（G 板当前姿态并非严格水平）；
- 期间 `g_imu_yaw` 全程 ready（phase=Ready），读取/时序错误均为 0，`translation_heading.available=1`。

## 2. 整车转动：垂直轴与手性（关键结论）

操作：云台与底盘相对不动，整车从上往下看**逆时针**慢转约 90°，停住，再顺时针转回；DAP 只读 G 板，采样 90.2 s（2000 点，约 22 Hz）。

- 逆时针段（t≈20.5–23.4 s）：
  - `g_imu_yaw.angle` 增量 **+1.4478 rad（+82.95°）**；
  - `translation_heading.angle` 增量 **+1.4480 rad（+82.96°）**；
  - `corrected_gyro[2]` 积分 **+1.4486 rad（+83.0°）**，与板内积分一致；
  - X 轴耦合约 `-0.076 rad`（约 4.4°，与 3.08° 静态 pitch 倾角的 `sin` 分量量级吻合），Y 轴约 0；
- 转回段（到 t≈31.8 s）：航向变化约 **-91.3°**，X 轴耦合同量级反向；
- 全程 `phase=Ready`、`available=1`，无读取/时序错误；静止段漂移仍约 `0.01°/s`。

### 结论

1. G 板竖直陀螺轴为 **Z 轴（索引 2）**，安装矩阵为单位阵；
2. **G 板原始 Z 陀螺在物理逆时针转动时为正值**，与 C 板实测一致（C 板此前的只读诊断中整车逆时针约 90° → C 航向 +97°，轴 2、符号 +1）；
3. 原代码 `kStandardGimbalYawWorldRotationSign = -1.0f` 会把 G 的 +83° 投影成 -83°，与 C 的正航向相反；同转时 G 与 C 的换系误差叠加，正是“同转约 2a”的来源；
4. 测试里原先假设“G 原始陀螺与 C 相反手性”与实车不符，已同步修正。

## 3. 代码改动与验证

- `Skywalker/Application/Src/app_robot.c`：`kStandardGimbalYawWorldRotationSign` 由 `-1.0f` 改为 `+1.0f`，并更新注释；G、C 航向均统一为俯视逆时针为正；
- `tests/yaw/test_g_imu_direction_pipeline.c`、`tests/yaw/test_gimbal_publication.c`：把 G 原始陀螺注入符号和投影期望改为实车标定结果（G、C 同为 CCW 正），更新相关断言与注释；
- 未修改 C 板生产代码、协议、Yaw/Pitch 直接控制、拨轮与操作轴映射；
- `build/yaw-host` 20/20 回归通过；G Debug/Release 重新编译通过（Debug Flash 115216 B / RAM_D1 81768 B；Release Flash 63700 B / RAM_D1 80400 B）。

## 4. 待实车验证

- 烧录新 G 固件后先做同转验证：整车与云台相对不动转 ±90°，前推空间方向应随车转约 1a（不再 2a）；
- 再验证单转云台：只转 Yaw 关节 ±45°/±90°，`Δφ_G ≈ 关节角`、`Δψ_C ≈ 0`，前推方向跟随云台；
- 后续待办：C 板恢复非阻塞陀螺零偏标定（目前 `gyro_offset` 恒为 0，约 0.21°/s 漂移主要来自原始零偏）；G 板 3° 倾角是否需要水平投影补偿，待同转/不同 Pitch 姿态实测后再决定。
