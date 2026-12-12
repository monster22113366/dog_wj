# G4 开发报告

R 基线冻结为 `6f3ea85725c07ab895156c382e307a21ca980955`。提交前逐项核对 Dot Gate R.1 的 265 个文件和 Git 索引。原始清单 SHA-256 为 `94b74a5c61a5f20b0867997f5cd5d70f7068cf5381acf0272307f085b7f5bd14`。R 提交包含 93 个相对 G3.2 变更的正式文件。G4 修改留在工作区，等待 Dot 独立验收。

| 层 | 文件 | 接口和所有权 |
|---|---|---|
| BSP | `USER/BSP/usb/usb_ecm.c/h`、`usb_link.h`、描述符和移植配置 | 私有 USB 对象、Ops、IRQ 配置及接收接点。TinyUSB 独占 OTG_HS。USB ISR 经 RT-Thread 中断边界进入，即时撤销旧代际，网络线程推进 USB 事件 |
| Component | `USER/Component/network/network_transport.c/h` | 私有 netif、PCB、有界收包和静态发送暂存。注入 BSP 以太网发送函数，用回调上报已绑定对端 UDP |
| Component | `USER/Component/network/mcu_udp.c/h` | 无状态 V2 编解码及半范围比较 |
| APP | `USER/APP/network/app_network.c/h`、`network_snapshot.h` | 维护截止时间、16 项 STATE 引用、单会话、128 项防旧会话表和诊断快照。公开 `app_network_read(buf,size)` 调用自身 Ops |
| APP | `USER/APP/motor/app_motor.c/h` | 原 Motor 对象管理轨迹、邮箱、网络代际与时效。实际力矩及 STOP 由原控制和双总线线程裁决 |
| APP | `app_init.c`、`thread/app_thread.def`、Observer | 固定依赖通过私有函数指针装配。Observer 读各发布快照，通过 O01 生成代码编码 |

Network 线程 `ecm` 使用 AXI 4096 B 栈，优先级 16，时间片 1 Tick。它低于控制 4、遥控 6、RS485 8 与姿态 10，高于 O01 20。既有线程配置沿用 R。每次轮询最多处理四个 TinyUSB 事件和一个暂存 Ethernet 帧，然后延时一 Tick。IPv4 支持静态寻址、ARP、ICMP 与 UDP，lwIP 使用 `NO_SYS=1`。STATE 允许因背压跳号，ARP 缓存未解析时只发限频查询。控制线程独立推进。

## USB 接合与依赖

PA11/PA12 使用 OTG1 FS AF10。STM32H723 的 OTG_HS 核使用内置 12 Mbit/s FS PHY，OTG_HS_IRQn 优先级 7。PLL3Q 取 HSE 24 MHz ÷ 6 × 96 ÷ 8 = 48 MHz。CubeMX 管理既有时钟和外设，USB RCC、GPIO、PHY、IRQ 由 BSP 经 CMake 集成。IOC 的既有未配置 USB 频率显示属于生成器数据，BSP 选择实际 USB 时钟。TinyUSB 采用 DWC2 从模式 FIFO，USB DMA 禁用。VBUS 接线待实机确认。可观察的总线事件和 MCU 60 ms 租约负责撤权。实验室描述符采用 `CAFE:7230`，发布前须有相应 USB 标识授权。[MC02 V1.0 原理图](https://github.com/dmBots/DM-MC02/blob/d65a3688981405dc205f628f1a026bde8cf8303e/drawings/2d/schematics/CtrBoard-H7_V1.0-240124.pdf)

- TinyUSB 0.21.0，MIT。沿用只读 `im6014_test/Middlewares/TinyUSB`，继承数据 alt/reset 接点，补充 deferred 入队前失效通知、ECM 端点提交返回值与重新选择 alt 1 后的 OUT 续挂。[上游版本](https://github.com/hathach/tinyusb/releases/tag/0.21.0)
- lwIP 2.2.1，BSD 3-Clause。沿用只读台架源码，项目配置独立。实际参与链接的单元见 `cmake/g4.cmake`。[上游版本](https://github.com/lwip-tcpip/lwip/tree/STABLE-2_2_1_RELEASE)

## 轨迹与时基

起立和下蹲共用五次插值与到位流程。起立先确认所有关节速度在配置容差内，初始参考来自校准后的反馈。运动转下蹲锁存当前已限速参考的位置与速度，指定初始加速度为零，终点速度和加速度为零。共同步长限速、耦合约束、PD 的实际速度反馈与最终整数限矩继续生效。Motion 来源的下蹲和折叠保持沿用姿态保护。约束介入时，以实际执行参考和实时反馈评估到位。

`stand_ms=2000`、`settle_ms=100`、`travel_grace_ms=1000` 为离线候选值，给 500 Hz 下的过渡、连续到位及有限等待提供初值。实际下蹲时长、位置和速度容差、机械组合约束及力矩限制需标定。默认 profile 未批准，保留未映射配置。

网络时间使用扩展后的 RT Tick。Motor 和 IMU 各自求龄，再计入快照后经过时间。O01 DWT 断点、主机分析质量及固件身份继续独立工作。

## O01

`network` 10 Hz，每帧 99 B，含连接、代际、断线、UDP、会话、ACK、停止原因及 epoch。`motor_trajectory` 25 Hz，每帧 184 B，含终值、插值、执行参考速度、进度、到位掩码及完成状态。实际执行参考和反馈复用旧 `motor_joints`，位置误差由最终值减反馈获得。

两组加 5,590 B/s，System 多 420 B/s。总目标 30,900 B/s，R 基线 24,890 B/s。8191 B 上行有效环无读取约 0.265 s 填满，沿用丢整帧与统计。各版本采集使用对应的 ELF/schema。

G4.1 已将核准十二轴 Profile 接入上电自动校零。操作者须在冷启或复位前放好机械折叠姿态。校准完成后继续禁能，等待合法遥控和控制请求。实机步骤见 [运行手册](G4_RUN_MANUAL.md)，定向证据见 [G4.1 整改报告](../G4_1/G4_1_FIX_REPORT.md)。
