# G3 集中人工实机验收

以下步骤供 G1～G4 集中实机验收时执行。先让电机动力隔离，保证独立的硬件断电急停可用。默认配置只采集传感与遥测。

## 板卡、镜像和基线

1. 核对实际 MC02 板版、STM32H723VGT6、24 MHz HSE、VCAP 和供电。使用 CubeProgrammer Option Bytes **Read** 记录 `CPUFREQ_BOOST=1` 和 `TCM_AXI_SHARED=00`。如需调整，按 S01 手册经用户确认后手动配置、重新上电、只读复查。先完成 G1 的 SRAM/ECC、MPU、Cache、DWT、FPU、RTT、RT Tick 和独立时间基准测频。[S01 手册](../../USER/S01-hardware.md) · [G1 手册](../G1/hardware.md)
2. 保留 G2 的实际电机型号、ID、A/B、参考地、响应上界、DE/TC、力矩、温压和机械包络前置项。电机动力保持隔离，完成本手册的 IMU、遥控和 O01 测试后再按 G2 递增范围。[G2 电机手册](../G2/hardware.md)
3. 构建四项联合自测，通过 CubeProgrammer 人工烧录并校验 HEX。附加 Ozone 后加载同镜像对应的 ELF，所有地址使用匹配的符号。检查 `g3_self_test_result=1`、`g2_probe.protocol_pass=1`、S01 探针以及 HardFault 状态。每次只使用一个探头会话。带动力验证时避免断点影响控制。

```sh
cmake --preset Debug -B build/G3-SelfTest \
  -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON -DG2_SELF_TEST=ON -DG3_SELF_TEST=ON
cmake --build build/G3-SelfTest
arm-none-eabi-objcopy -O ihex build/G3-SelfTest/dog_wj.elf build/G3-SelfTest/dog_wj.hex
arm-none-eabi-nm -nS build/G3-SelfTest/dog_wj.elf | \
  rg 'g3_self_test_result|s01_result|g3imu_stack|g3rc_stack|_SEGGER_RTT|bmi088_[rt]x|sbus_dma'
```

## BMI088 与姿态

| 顺序 | 操作与放行证据 |
|---|---|
| 识别 | 按原理图确认 CSB1/CSB2 与对应 DRDY，确认板上 U18 的电源和方向。上电看 `attitude.status`，0 尚未启动、1 芯片识别期/失败、2 自检期/失败、3 配置期/失败、4 采集、5 DMA 锁定。 |
| SPI | 用逻辑分析仪看 PB13/PC1/PC2_C 及两个 CS。核对模式 3、约 8.59 MHz、CS 不重叠、ACC dummy 字节和 GYRO 无额外 dummy、传输完整结束后解除 CS。定位失败时检查 SPI2 GPIO 路由和 PC2/PC3 模拟开关、EOT、DMA2、时钟。 |
| 原始采样 | 保持静止，看 GYRO rad/s、ACC m/s² 和温度；以实测参考核对两 DRDY 约 1000/800 Hz、有效位与龄期。用示波/逻辑分析仪测实际率和从 DRDY 到首 SCK 的延时，记录 lost、SPI/DMA/超时。 |
| 坐标 | 记录 MC02 实际安装姿态。逐轴比对已知向上轴、正转方向和手性，确定前/左/上的有符号排列，保证为正交右手坐标。更新 `mount_axes`，审核后设 `mount_verified=true`。 |
| 初始化 | 台架静止约 350 ms 以上，检查实际至少 300/230 个有效样本、三轴 bias、姿态有效位。水平安装时 ACC 的 Z 指向上，`gravity_body≈[0,0,-1]`。分别做正负 Roll/Pitch 和相对 Yaw，核对方向和四元数范数。 |
| 扰动与断流 | 固定机架条件下验证振动、移动和静止恢复；观察创新、R 倍率、协方差及拒绝统计。关闭传感输入或用安全的隔离测试夹具触发丢失，核对 gyro、accel 与姿态有效位的时序。恢复后静止重建参考。 |
| 倾角 | 机构清楚且独立工装限位时才测真实危险姿态和有效模式范围，再核准 `motion_min_up_z`。默认倾角守卫未放行。记录姿态误差及漂移时区分合成基准、已知姿态量具与实际 IMU。 |

## SBUS、模式和安全

1. 电机隔离时检查 P6 信号、5 V、参考地与板载反相。在 UART5 RX 侧确认空闲高电平、100000 baud、8E2、25 B 帧节律。若全帧 parity/format 错，检查接收器 SBUS 输出选项、Q1 电平和反相，核实 USART 的 RXINV、数据位、BRR 与时钟。
2. 对照真实发射机通道 Monitor 和 O01 `remote.channels`，登记 SB 三挡、SD 按下/松开、实际回中速度输入。核对 SB 的稳定确认、SD 的即时路径、死区、方向和 `vx_ref`。只有确认通道、极性和限值后才打开 `remote_config.verified`。软速度参考不会生成电机关节目标。
3. 检查失联和 Failsafe。按接收机手册验证 Frame Lost 与 Failsafe。安全地断开接收机或关闭发射机，核对两标志、`age_ms`、`valid`、`vx_ref=0`。恢复健康帧后状态可重新观测，旧使能和旧目标保持作废。
4. 停在 STOP-only 时操作遥控挡位、急停、释放、断线。确认电机仍只走 STOP。确认 Stand 需要外部新目标，Motion 额外需要有效姿态。被动挡只有在实际已使能并且安全时才启动受控下蹲；上电处于被动挡保持禁能。
5. 完成 G2 的低力矩、硬件急停、实际零位与接线后，才验证实际 G2/G3 协作。用逻辑分析仪核对 SD 最后一位、UART IDLE、RS485 FOC 取消、下一可用 STOP、真实 USART TC 及电机停止反馈。分别制造安全的通信异常和 SD 急停，验证健康总线继续发 STOP。故障解除和新明确使能后才能复测。
6. 使用确证的训练部署文件核对轴侧、默认角、增益、控制周期、缩放和训练力矩。受限单电机按 G2 手册独立校验，保留真实机械/温压/速度限制和经过核准的十二轴 `motor_profile`。实机未知项目见 [接口与训练参数](interfaces.md)。

## O01、并行时序与故障记录

```sh
python3 -B tools/telemetry/capture.py --elf build/G3-SelfTest/dog_wj.elf \
  --name g3_imu_remote --probe cmsis-dap --swd-khz 4000
```

使用 J-Link 时替换 `--probe jlink`，切换探头会话前关闭 Ozone。保存 `raw.bin`、当前 schema、ELF/MAP、采集元数据与 CSV。对照 `attitude`、`remote`、`motor_control`、`motor_feedback` 和 `motor_joints` 的不同时间和质量。RTT 断开或环满时重连开启新会话、核对丢帧并确认控制任务继续推进。

并行记录 500 Hz 控制超期、IMU work_cycles 与两路实际样本间隔、UART5 丢帧、RS485 时间、最坏 SD→STOP 时延、各静态线程高水位和 SCB Fault。用匹配 ELF 定位堆栈和 DMA 缓冲。若 RS485 锁定为无 TC 或未归还 DMA，按 G2 安全断动力、确认状态并复位；反复出现需核查 DE、收发器、USART 与 HAL 终止路径。若 O01 System 质量为 6，记录段内的时间断点，禁止将该时间区段直接用于真实时延结论。

仍待实机确认 MC02 板版和供电、Option Bytes、真实频率、传感器良率和安装、SBUS 映射、训练参数、机械安全包络、RS485/停止/迟到上界、真实并行最坏时序。报告实测值、仪器和原始记录，避免把主机替身和合成算法结果写成板上结果。
