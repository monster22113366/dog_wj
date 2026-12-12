# G3 板级、遥控与训练参数

## MC02 V1.0 与 BMI088

达妙 V1.0 原理图第 2 页的 U18 两路供电均为 3.3 V，PS 接地，两个 SDO 共用 MISO。PC0 对 CSB1（加速度计），PC3_C 对 CSB2（陀螺仪），PE10 接 INT1、PE12 接 INT3，分别作两颗传感器 DRDY。SCK 为 PB13，MOSI 为 PC1，MISO 为 PC2_C。STM32H723VGT6 的 PC2/PC3 数字功能经 SYSCFG PMCR 模拟开关接到实际封装焊盘。CubeMX 初始化 PC3 开关及两 CS 高电平，BSP 在首次 SPI 读之前显式闭合 PC2 开关。安装方向涉及 MC02 在机器人内的实际朝向，目前仅用身份矩阵作台架诊断，未获得机体映射确认。[达妙 MC02 原理图](https://github.com/dmBots/DM-MC02/blob/d65a3688981405dc205f628f1a026bde8cf8303e/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf) · [STM32H723 数据手册](https://www.st.com/resource/en/datasheet/stm32h723vg.pdf) · [ST MCU 硬件应用笔记](https://www.st.com/resource/en/application_note/dm00663674.pdf)

| 外设 | CubeMX 及运行配置 |
|---|---|
| SPI2 | AF5，8 位全双工、软件 NSS、模式 3。PLL1Q 137.5 MHz ÷16 = 8.59375 MHz；Bosch 标称 SPI 上限 10 MHz。TP3/TP4/TP5 可供测量。 |
| SPI2 DMA | DMAMUX SPI2_RX → DMA2 Stream3，SPI2_TX → DMA2 Stream4。Normal 字节模式，TX/RX 各 32 B，处于 D2 非缓存区。 |
| EXTI、SPI2 EOT | PE10/PE12 上升沿由 EXTI15_10 服务。加速度 INT1、陀螺 INT3 为高有效推挽。SPI2 总线验收使用 HAL 传输完成回调，硬件 EOT IRQ 处理实际结束，之后释放 CS。 |
| 中断优先级 | SPI2/DMA2/EXTI 和 UART5/DMA1 Stream4 为 6。两路 RS485/原 DMA1 Stream0～3 保持 5。HAL 与 RTOS 共用 1 kHz SysTick，优先级 15。 |

上电后先以 ACC 读事务拉动 CSB1 完成 SPI 选择，再核对 ACC 0x1e 和 GYRO 0x0f。初始化执行 ACC ±自检激励（自检过程 ±24 g 量程）、GYRO BIST、软件复位、二次 ID 检查与关键寄存器读回。加速度器每个 SPI 读在地址后有一个额外 dummy，陀螺没有。驱动对 ACC 设置 ±6 g/800 Hz/Normal，对 GYRO 设置 ±1000 °/s/1000 Hz/116 Hz；加速度事务涵盖温度 0x22–0x23。自检和配置有规定等待时间，在 IMU 线程以 RT 延时让出。初始化失败维持明确故障状态。正常采集由 DRDY 和 DMA 事件驱动，失败时尝试 HAL 终止。DMA 归还无法确认时锁住，复位前不复用。[BMI088 数据手册](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) · [Bosch BMI08x Sensor API](https://github.com/boschsensortec/BMI08x_SensorAPI)

样本时间为 EXTI 进入回调时采得的 DWT 与 HAL Tick。它包含传感器内部滤波和 IRQ 延迟，保留同源更新序号。两个采样序列由独立传感器的 DRDY 驱动。驱动暂存每路最新事件，若延迟超过 1 ms 或读期间出现更新则丢可疑样本，计入 lost。应用在 8 ms 新鲜门槛之外、数据饱和或 DMA 锁定时丢弃姿态有效性。过期后重新执行静止初始化。正常一次 20 B 事务含温度，不需第三次抢占 SPI 所有权。

## MC02 SBUS 与遥控

达妙原理图第 5 页 P6 的信号脚经 Q1、R19 上拉进入 UART5_RX PD2，电路在板上做反相，实际接传统反相 SBUS 时 MCU RXINV 关闭。实机接收器若配置了非反相输出，应先核对波形和线路。5 V/GND 与信号脚仅按实际版次丝印和原理图接线。[达妙原理图第 5 页](https://github.com/dmBots/DM-MC02/blob/d65a3688981405dc205f628f1a026bde8cf8303e/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf)

- UART5 RX AF8，D2PCLK1 137.5 MHz，PRESC=1、16 倍采样。100000 baud 采用 BRR=1375，名义整数分频误差为零。STM32 字长 9 位加 EVEN 产生八数据位与一奇偶位，停止位 2。CubeMX 异步模式需要分配 PC12/TX 才会生成 UART5，最终 UART5 仅开启 RE。保留的 USER CODE 释放 PC12 的复用功能。
- UART5_RX 用 DMA1 Stream4 Circular 的 128 B 非缓存区。IDLE/HT/TC 通知公布生产者游标，DMA TC 提升圈数。所有权为 DMA 写入、遥控线程复制至本地，复制前后检查因回绕导致的数据覆盖。已知 15.36 ms 线路环周期下，消费间隔达到 15 ms 时主动丢弃有歧义窗口；恢复时从新字节重新同步。提交游标只在实际事件推进，数据读取与帧边界无绑定。
- 继承 25 B、头 0x0F、尾 0x00、十六路 11 位值的标准 SBUS 布局。标志包含 CH17/CH18、Frame Lost 和 Failsafe。候选坏帧滑动寻找下一头。此格式没有强 CRC，加入连续健康帧的模式稳定门槛，实机必须验证接收机波形和失联设置。[SBUS 参考实现](https://github.com/bolderflight/sbus)

| ET07/RF207S 候选 | 本机依据与实现 |
|---|---|
| SB = CH5 | 来自 `dog_test/USER_FILE/App/app_rc.h` 的下标 4。低/中/高阈值 700/1350，三帧一致后接受 0 被动、1 站立、2 运动。 |
| SD = CH9 | 参考下标 8。≥1360 急停，≤1158 松开，期间保持。正常帧即时处理，走 STOP epoch 优先通道。 |
| 速度 = CH2 | `dog_test` 的 CH2 自回中前后摇杆。当地参考配置的 SC/CH8 是有定位三段开关，未获得新的 SC 自回中映射证据。集中候选目前选 CH2，确认实物后改 `remote_config`。 |
| 常数 | 353 / 1024 / 1695，死区 0.12，100 ms。对中心两侧分别归一化，死区外连续重标度。速度上限 0.5 m/s 为暂定参考量，仅用于观测及未来 G4。 |

Frame Lost 或 Failsafe 都不会刷新有效接收时间。观察量分别提供最后接收活动、最后健康帧年龄、两标志、急停和链路有效性。实际遥控器型号、开关极性、增减方向仍需实机确认，默认 `remote_config.verified=false`。

## RL 参数调查

| 关节 | Kp | Kd | 训练单位 | 对应来源 |
|---|---|---|---|---|
| Roll | 待确认 | 待确认 | 待核训练接口 | 未发现可对应当前十二轴模型的配置 |
| Hip | 待确认 | 待确认 | 待核训练接口 | 同上 |
| Knee Motor | 待确认 | 待确认 | 待核训练接口 | 同上 |

在 `/home/monster/Projects/rl-workspace/prj`、`/home/monster/Projects/ELECT/my_project/MATLAB_SIM/dog_sim/rl`、`dog_monster/dog_mujoco_sim`、`dog_test` 及 `/home/monster/Projects/ROSys` 按十二轴名、`stiffness/damping`、Kp/Kd、动作与 decimation 搜索。找到的 `ROSys/rosys/assets/robots/dog_test_8dof.json` 是八轴同轴五杆，`dog_mujoco_sim/model/dog_s06a.xml` 是旧八主动轴工作模型。MATLAB_SIM 的 X30 模型和公开 MuJoCo 训练示例对应其他机械构型。图中可辨识的三种轴名无法补出右侧数值。当前未能确认十二轴训练顺序文件、默认角、动作缩放、周期或 decimation、训练力矩阈值和训练轴侧语义。物理 IM6014 减速比仍沿用 G2 的 38/3。旧仿真中的 8 倍传动与被动闭链参数未写入固件。

后续以对应十二轴模型和训练部署配置核对关节轴侧、Kp/Kd 单位、执行周期及命令力矩。只有经安全限值复核和低力矩台架验收的数据才填写生产 `app_motor.c` 的 `motor_config`（G3.2 基线位于 `motor_profile.c`），同时实测总线、ID、方向、零位与机械限制。
