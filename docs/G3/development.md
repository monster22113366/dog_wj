# dog_wj G3 开发报告

## 基线与六项回归

G2 审核结论为 CONDITIONAL PASS。对 `../dog_wj-archives/dog_wj_G2_20261208/` 的源码指纹、HEAD、暂存状态和交付归档做了核对。201 个源码指纹相符，55 个待提交文件的索引内容逐一匹配。用户授权的 G2 基线为 `18b93c295c0b35def50f2c4b068405fe5de7e2da`，工作区审核证据与早期 G1/G2 归档保留。G3 留待 Dot 独立审核和后续集中实机验收。

| 缺陷 | 改动位置、行为 | 定向离线验收 |
|---|---|---|
| G2-P2-01 整数力矩 | `motor_policy.c` 根据关节限值和减速比求 `floor(2560·τlim/N)` 并复核整数反算。`im6014_write_limited()` 在生成 CRC 前限定最终 i16。通用编码仍按协议就近取整。 | 实际 APP 发帧夹具检查 0.098 和 0.300 N·m 的整数边界 19/60，覆盖正负方向、小于 1 LSB、协议正负边界及 CRC。约束属于理想减速换算下的命令值。 |
| G2-P2-02 零位连续性 | `motor_feedback_update()` 分别保存 RX DMA 完成 RT Tick、满足模式和驱动诊断的反馈时刻、可标定位置时刻。模式错帧保留原始数据且不刷新参考。超过阈值、编码器错误或位置不连续撤销折叠参考。 | 正确 CRC 的模式错帧持续 22 ms，原始时刻刷新而最近位置时刻保持，6 ms 连续门槛导致零位失效。恢复后需明确重新确认折叠并校准。 |
| G2-P2-03 无 TC | `rs485.c` 先等待 HAL abort 和两个 DMA READY，再等待真实 TC，之后进入 250 μs 静默。DMA 释放等待 1 ms，TC 等待 3 ms，逾期锁定该总线。锁定恢复需要断动力并诊断后复位。 | 模拟 TC 在窗内恢复、10 s 低电平、迟到 TC 仍锁定、另一端口继续 STOP。协议无法唯一识别任意迟到的同 ID 帧。 |
| G2-P2-04 O01 时间域 | `app_motor_observe()` 复制各自来源。`motor_feedback` 带原始接收/观测时刻、模式匹配、解码及参考质量。`motor_joints` 带控制发布时刻、快照年龄与关节有效掩码。 | 生产 APP 夹具复现原始数据有效而发布快照无效，两者输出独立。统计区分已解码 `ok`、`mode_error` 和真正 `bad_frame`。 |
| G2-P2-05 目标时钟 | `app_motor_control_thread()` 先处理邮箱并复制请求、反馈，然后取评估 RT Tick。目标提交入口以实际接受 Tick 为准，将校验等待计入 40 ms 引用年龄。 | 真实 APP 夹具注入邮箱内额外 Tick，检查同 Tick、Tick 回绕与 40/41 ms。控制策略测试 60 ms 仍有效、61 ms 过期时输出决策置为禁能。 |
| G1-P2-03 DWT 剩余项 | `telemetry.c` 将异常置为待报告。下一次成功送出的 System 帧才解除待报告。恢复期间已验证的增量继续累计，实际异常采样帧的时间戳用 V1 哨兵。 | 用例覆盖无帧坏拍、两个计数器回绕、恢复、RTT 满环、再次异常及后续成功 System。6 表示上次成功 System 以来有时间断点，可伴随已恢复累计时间。 |

Nano 的既有 Release 警告来自 `thread.c:797`，最终镜像未链接 `rt_thread_control`。保留 G2 对 HardFault 的 AAPCS 对齐补丁，无新的第三方源码修改。新增 HAL SPI 文件来自 CubeMX 对应 FW_H7 V1.12.1。BMI088 寄存器依据 Bosch 文档实现，SBUS 解码继承 `dog_test` 的 16×11 位布局。

## 初始化、线程与接口

```text
复位 → S01 SRAM/ECC/MPU/Cache/时钟 → CubeMX GPIO/DMA/USART/SPI
     → RTT/O01，RT-Thread 调度器及静态事件 → 单级抢占调度
     → 500 Hz 控制与 RS485，BMI088/ESKF，SBUS/遥控，O01
```

| app_thread.def 实表 | 入口 | 栈 | 优先级 / 时间片 | 调度来源 |
|---|---|---:|---|---|
| g2ctrl | app_motor_control_thread | DTCM 3072 B | 4 / 1 | RT Tick，2 ms 绝对周期 |
| g2bus | app_motor_bus_thread | DTCM 2048 B | 8 / 1 | UART/DMA + 1 Tick 到期检查 |
| g3rc | app_remote_thread | DTCM 1536 B | 6 / 1 | UART IDLE、DMA 通知 + 5 ms 安全与覆盖检查 |
| g3imu | app_attitude_thread | DTCM 3072 B | 10 / 1 | EXTI、SPI/DMA + 2 ms 监视 |
| g1probe（G1 自测） | app_probe_thread | DTCM 1024 B | 5 / 1 | 既有 2 ms 探针 |
| o01 | app_observer_thread | AXI 2560 B | 20 / 1 | 100 Hz 观测线程 |

新增 IRQ 统一由生成的中断入口执行 RT-Thread 入出栈。中断产生短通知，应用线程处理解码、滤波和控制。DMA 缓冲位于 D2 非缓存段，SRAM 初始化先于外设访问。CubeMX 留用 S01/G1 自主链接脚本及供电补丁，HAL 和 RTOS 仍共用原 SysTick。

| 模块 | 接点与职责 |
|---|---|
| `BSP/bmi088` | SPI2 唯一事务所有者，双芯片上电检验、DRDY 时间、DMA 采集、物理量及状态 |
| `Component/eskf` | `eskf_start/predict/accel/gravity/reset`，纯 C 算法 |
| `APP/attitude` | 机体轴变换、静止初始化、异步样本关联和姿态发布。`app_attitude_snapshot()` 可供 G4 读取 |
| `BSP/sbus_uart` 和 `Component/sbus` | UART5 Circular DMA 流交接、失步恢复、标准帧及数字标志 |
| `APP/remote` | ET07 候选配置、模式与速度参考、急停及失联。`app_remote_snapshot()` 提供 remote_mode、vx_ref、质量 |
| `APP/motor` | 统一输出决策、STOP epoch、整数帧限幅和实测输入快照。新增 `app_motor_remote()`、`app_motor_attitude()` |

## 本地安全

- SD 在正常解码帧直接改变急停状态，绕过 SB 三帧确认。遥控与既有急停输入共享 STOP epoch 的优先动作，禁止互相清除；两路总线分别取消在途 FOC，下一可用机会优先 STOP。发送前在 IRQ 门槛内复查 epoch、急停和实时许可。已进入 USART 移位器或电机的位无法撤回。
- Frame Lost 与 Failsafe 都使速度参考归零，停止刷新有效帧时间并立即撤销十二轴许可。无新有效帧超过 100 ms 也撤销许可。重新入网等待健康帧及稳定模式，G2 安全条件与新明确使能仍适用。
- Mode 1 需要有效遥控站立许可和外部真实目标。Mode 2 还需要八毫秒内的两源 IMU 及有效 ESKF、已确认安装映射，并检查已批准的倾角边界。G3 编译默认未批准安装和倾角参数。角度守卫使用 `-gravity_body[2]`，候选值 0.70 不会在默认配置下生效。加速度观测暂时被拒绝时，估计器可继续使用新 gyro 预测。
- 遥控被动挡映射 Mode 3，仅在已经主动、健康、可控时交给 G2 下蹲。冷启动、普通遥控切换或遥控连续性恢复均不会替外部生成站立/运动目标。掉线、姿态故障、通信故障或急停直接走 STOP；受限单电机自测可独立于姿态/遥控连通性运行，已确认遥控的 SD 仍具有优先权。
- 三个部署门槛保持关闭。电机 `motor_profile` 未配准，遥控语义 `remote_config.verified` 未确认，IMU `mount_verified` 未确认。默认只输出观测，没有电机发送。G2 的 STOP 请求、UART TC 和停机反馈继续分开。现场仍需独立硬件断电急停。

## O01、资源与验收

| 组 | Hz | payload / 线长 B |
|---|---:|---:|
| system | 10 | 193 / 213 |
| g1 | 25 | 68 / 88 |
| motor_control | 25 | 45 / 65 |
| motor_joints | 10 | 344 / 364 |
| motor_bus | 10 | 90 / 110 |
| motor_feedback | 10 | 570 / 590 |
| attitude | 25 | 223 / 243 |
| remote | 20 | 91 / 111 |

名义共 24,890 B/s。8191 B 有效 Up 环从空到满约 0.329 s，满环丢整帧，优先级和非阻塞路径沿用 G2。姿态 Euler 只在 O01 的观测复制阶段计算。IMU 与遥控采样用各自时间；O01 V1 帧时间是观测发送时间基准，原始数据不能用帧时间替代。G1/G2 旧归档应配套使用各自 schema。任何 RTT 下行仍只供 G1 自测。

离线运行五档固件、ELF/MAP 与 IRQ 验证、G1 Python 回归、G2 协议和状态回归、G3 BMI088/SBUS/APP 主机夹具及合成 ESKF 对照。主机替身验证生产 C 的回调与事务边界。BMI088 的实际 SPI 波形、帧间延时、采样率、G2/G3 并行最坏调度、实机堆栈高水位和 RS485 STOP 行为均待实机。SPI 纯线路时间为 gyro 7 B 约 6.52 μs、accel 20 B 约 18.62 μs，占 SPI 约 2.14%。滤波 FPU 运算、CS/EOT 与 IRQ/调度开销由 DWT 指标和独立波形验收，未以理论线路占用推定实板 CPU 负荷。

新增 DMA 使用 192 B，常规共 320 B（RS485 128 + BMI088 64 + SBUS 128），三个 BSP 各自的缓冲与 RTT 不重叠。Flash 占用分别为 Debug 111,712 B、Release 58,248 B、联合自测 Debug 116,840 B、联合自测 Release 61,616 B、G3 单独自测 112,160 B。常规 AXI .data/.bss 为 264/11,056 B，DTCM .dtcm_bss/MSP 分别为 10,000/1,024 B。GCC 单函数栈帧最大值中，控制入口 864 B、遥控入口 464 B、IMU 入口 104 B、滤波校正 888 B。栈帧数值不包含完整调用链及中断现场。各档完整资源及地址在 `evidence/resources.log`、`stack-frames.log` 和各镜像 MAP。联合自测开启 S01/G1/G2/G3，G3 单独自测的启动向量也单独构建；正常固件没有 G2 自测邮箱与 G3 合成向量。CubeMX 在隔离副本实际运行，供电补丁恢复后 Debug 与 Release 的 Flash 镜像和 schema 与工作区对应值一致。CubeMX 日志保留禁用的 DMA 高级参数、未启用 USB 和 MEMORYMAP 的导入诊断，实际外设、生成文件与复建结果已另行核对。隔离副本改变 attitude JSON 频率后生成源码、schema、固件随之更新，恢复 JSON 后产物字节与原值匹配。G2/G3 主机夹具还通过 UBSan 与浮点转换检查。[复验与证据索引](README.md)
