# G2 板级、协议与配置依据

## MC02 RS485

| 软件编号 | MCU | AF7 TX / RX / DE | 达妙 V1.0 原理图 |
|---|---|---|---|
| 0（计划 RS485-1） | USART2 | PD5 / PD6 / PD4 | U5 → P4，A2/B2 |
| 1（计划 RS485-2） | USART3 | PD8 / PD9 / PB14 | U6 → P5，A1/B1 |

V1.0 原理图第 1 页核实 MCU 与引脚，第 5 页的 U5/U6 把高有效 DE 和低有效 RE# 接到同一信号，RO 有上拉，预启动 RX 时本板发送期间接收器应禁用。图纸示出 R15/R16 各 120 Ω 跨 A/B、3.3 V 共地和 PSM712，未标 U5/U6 型号。手册标称 10 Mbps。A/B 接口由两个信号脚引出，需确认实际板版次、器件标识、偏置/终端实装、接收器周转、对端 A/B 和公共参考地。MC02 板供电额定范围与 IM6014 驱动电源规格分别核对。[达妙官方 V1.0 原理图](https://github.com/dmBots/DM-MC02/blob/d65a3688981405dc205f628f1a026bde8cf8303e/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf) · [达妙手册与资料目录](https://github.com/dmBots/DM-MC02) · [Unitree 电机电源参数](https://www.unitree.com/IM6014/)

CubeMX 记录 USART2/3 的 RCC kernel mux 为 D2PCLK1、PRESC=1、16 倍采样、6 Mbps、8N1、TX/RX 同时启用。HAL 计算 BRR 取 23，137.5 MHz 时实际约 5,978,261 bit/s，距 6 Mbps 为 −0.3623%。DE 提前 16 个采样周期（约一位 0.167 μs），末停止位后释放，无额外 DE 去使能延时。USART2 使用 DMA1 Stream0 RX、Stream1 TX，USART3 使用 Stream2 RX、Stream3 TX。四路为 Normal、字节宽度、外设地址固定，USART 和 DMA IRQ 均为抢占优先级 5。在 RM0468 的互联矩阵上 DMA1 可访问 D2 SRAM，BSP 不把栈或 DTCM 作为 DMA 源或目的地。[STM32H723 数据手册](https://www.st.com/resource/en/datasheet/stm32h723vg.pdf) · [ST RM0468](https://www.st.com/resource/en/reference_manual/dm00603761-stm32h723733-stm32h725735-and-stm32h730-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)

## 时序及 500 Hz 预算

驱动先准备两缓冲和清理 UART 残留，再启动 RX Normal DMA 和 TX Normal DMA。ST HAL 的 TX DMA 完成只开启 USART TC 中断，回调在最后停止位后才记 TX 完成。RX DMA 与 USART TC 都到齐且在期限内才向 APP 发布帧。APP 进一步核对帧头、CRC、ID 和模式。120 Ω、电机响应延时及总线回波由实机确认。

| 项目 | 计算或软件约定 |
|---|---:|
| 线路时间，10 位/字节 | 1.6727 μs/字节 |
| 20 B 请求，26 B 反馈 | 33.45 μs，43.49 μs |
| 一事务纯线路开销，含提前 DE | 77.11 μs |
| 6 台/总线纯线路开销 | 约 462.65 μs |
| 两条总线并行 | 由较慢总线决定 |
| 试算每台周转 60 μs，调度与软件 25 μs | 六台合计约 972.7 μs。60/25 μs 为预算假设 |
| RX DWT 截止 | 请求起 240 μs。扣除标称线路开销约剩 163 μs 周转与 IRQ 预算 |
| 满期限的 6 台估算 | 六个 240 μs，加上每笔完成至下一笔启动的间隙，整体还剩 560 μs 达到 2 ms |

物理分组未定，验收时应用实际较长链路的台数重新计算。6/6 并行方案具备理论带宽，软件在 500 Hz 运行控制线程。总线实测需要独立观察每笔周转、队列服务抖动及实际每轴反馈间隔。电机允许配置 4 Mbps 时，137.5 MHz 与 BRR=34 给出约 4.044 Mbps 和 +1.10% 偏差，46 字节约 113.7 μs，若降档须重测容差和预算。默认采用 6 Mbps。

若超时、错误或取消，HAL 中断式终止事务，确认双 DMA 均已释放，丢弃 RX 与物理余波。静默期为 250 μs，有迟到字节时重新起算。等待事件的 1 ms RT Tick 会推迟软件进入恢复的时刻，但响应使用回调 DWT 时间戳判断 240 μs 的截止。无完成 IRQ 的异常恢复可跨一个或多个控制周期，剩余关节不会因扫描清零而长期饥饿。终止完成未能确认时保留缓冲并锁住该总线，需诊断并复位。IM6014 没有事务序号，同 ID 的旧合法帧仅能依赖验证过的最大响应时延与静默期隔离。超过隔离窗的任意迟到同 ID 帧无法由线格式单独识别。必须先用实际电机和线路验证上界，再开放主动控制。

## IM6014 N6014B-12.6

IM6014 采用 38/3 的转子与输出轴减速比，部件规格支持 4 或 6 Mbps。保留协议的有符号转子侧 SI 接口。R1 SDK 面向混合规格机械臂，其中按 ID 的减速比表和返回的输出轴量纲属于 R1 组合层。本模块采用本型号手册的转子侧尺度。转子位置为有符号 32 位累计表示，跨电机复位、长断链或异常跳变时撤销关节参考，后续显式重建折叠零位。跨多圈与实际编码器上电连续性待实机核实。[Unitree IM6014 规格](https://www.unitree.com/IM6014/) · [对应型号协议手册](https://wiki.aifitlab.com/unitree-motor-docs/unitree-im6014-motor-user-manual) · [Unitree R1 SDK 固定版本](https://github.com/unitreerobotics/r1-7a_sdk/tree/a5ba3af1bce75afe3322b9b59d23e563c3b52c71)

| 方向 | 字节偏移 | 解释 |
|---|---|---|
| 请求 20 B | 0–1、2、3 | FE EE，ID[3:0]、Mode[6:4]、看门狗[7]，保留 |
| 请求 | 4、6、8、12、14 | 转子力矩 i16 ×2560，速度 i16 ×64/(2π)，位置 i32 ×32768/(2π)，Kp i16 ×12800，Kd i16 ×51200 |
| 请求 | 16–19 | CRC32，覆盖 0–15（含帧头） |
| 反馈 26 B | 0–1、2、3、4、5 | FC EE，ID/Mode/超时，驱动 i8 ℃，绕组 u8 ℃，电压 u8 ÷2 V |
| 反馈 | 6、8、10、14、18 | 力矩 i16、速度 i16、位置 i32，同请求尺度逆换算；32 位故障；18–19 的高 3 位告警 |
| 反馈 | 20–21、22–25 | 保留；CRC32 覆盖 2–21 |

字节序显式小端。CRC 初始值 FFFFFFFF，多项式 04C11DB7，无反射与最终异或；每四字节先组成小端字，再以最高位优先处理。手册请求 CRC 的字段类型示例存在笔误，长度和实际 SDK 都为 4 B。绕组温度为 u8，保留编码和电压比例按 SDK 实验核对。量化取最近整数并饱和到线格式范围。APP 还会执行经确认的物理限幅。Mode 0 STOP 与 Mode 1 FOC 零力矩有不同物理语义。FOC 将通信保护位置 1，STOP 发 0。参考 SDK 说明断链保护进入阻尼状态，手册描述约 1 s；实际固件超时及制动/释放行为需实测。

### 官方 SDK 黄金向量

使用 SDK 0.1.0 提供的 x86_64 `MotorProtocol` 编译离线夹具。SDK 输入取输出轴量，ID 3 和 8 都属于 38/3。两条 FOC 向量用输出轴 `(tau,dq,q,kp,kd)=(±0.75,∓1.25,±0.8,3.25,0.12)`；主机测试将三种运动量和增益换算到转子侧后逐字节比对。反馈由独立逐字节多项式实现构造，再由 SDK `parseFeedbackPacket` 验证通过。全向量及边界用例见 `tools/tests/g2_motor.c`。

```text
STOP ID 3   fe ee 03 00 00 00 00 00 00 00 00 00 00 00 00 00 a1 78 f1 1a
FOC  ID 3   fe ee 93 00 98 00 5f ff 6f ce 00 00 03 01 26 00 d0 81 83 a0
FOC  ID 8   fe ee 98 00 68 ff a1 00 91 31 ff ff 03 01 26 00 a1 99 51 b8
反馈 ID 3   fc ee 93 f9 65 60 80 fd 58 00 ff 7f ff ff 00 10 04 00 00 60 00 00 dc b8 40 a6
SDK 输出    3 1 1 -7 101 48 -3.16666675 0.682056308 -0.49605608 0x41000 3
```

原理图 SHA-256 `3c1ca47e807d6c4031aac10af605021e85e47bd56c65f664543bb947ad35595d`。SDK 头文件 SHA-256 `fea7e3c453059ec365b6f09ab6489885c1c879f3e3ed9fe602cf55a4f7d1bb4f`，SDK .so SHA-256 `a2cc36961fff64a6c93d41cb9393534e2e14b1a31ed546d011f2630d87ccf976`。

## 十二轴资料与待标定项

| 逻辑序号 | 轴 | 实际总线、ID、符号和偏置 |
|---|---|---|
| 0–2 | FR_roll、FR_hip、FR_knee_motor | 待登记 |
| 3–5 | RR_roll、RR_hip、RR_knee_motor | 待登记 |
| 6–8 | RL_roll、RL_hip、RL_knee_motor | 待登记 |
| 9–11 | FL_roll、FL_hip、FL_knee_motor | 待登记 |

顺序来自用户确认的上位机协议。旧 `dog_test` 的 `app_motorSHS.c`/`app_motorQZB.c`、`dog_mujoco_sim/model/dog_s06a.xml` 和 `docs/S06_A02_Physical_Validation.md` 描述旧 CAN 系统的八个主动髋/膝轴与闭链；不能据此确定本批十二轴总线、符号、零位或安全包络。历史 `S06_B02_F1R_Fold_Model_and_Zero.md` 也标明实物承重点与装配分支尚待校准。正式 `motor_profile.c` 只将有官方型号依据的减速比填入，逻辑轴顺序固定，硬件参数和确认位保持未配置。

反馈老化暂设 6 ms，供 STOP 诊断及后续评估。正式控制还需录入每轴方向、折叠偏移、软/硬行程、限速和目标变化率、PD 增益、力矩限值、每腿保守组合带，以及温度、电压、反馈窗口、折叠稳定窗与下蹲时长。所有仿真/主机测试参数只存在于夹具。单轴自测软件上限为 0.10 N·m 关节命令、0.50 rad/s 和距人工零位 ±0.05 rad 软限，试验人员仍须验证空载夹具的更低安全限值。
