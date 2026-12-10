# R.1 两项架构 P1 整改

起点为 Dot 20261209_203251 审核的阶段 R 工作区。261 项路径及 SHA-256 全部一致，清单 SHA-256 为 `0f5fe1dfe11ae168026e24bfeb2e07d174a33695007d1b49aef8c6daccf67d68`。HEAD 为 `94abbf61fb9598ab726de47a0a5cbf439fb5e849`，暂存区为空。Dot 已关闭历史九项缺陷，本轮只整改 R-A01 与 R-A02。

## R-A01 私有对象及自身操作

| 模块 | 私有对象与配置 | 生产 Ops 和所有权 |
|---|---|---|
| BMI088 | `bmi088` 与 `bmi088_config`。同一对象持有两个 DRDY 时标、SPI 事务、超时、中止状态和统计 | `bmi088_register` 安装 Ops。g3imu 在线程内经 `start/poll/stats` 操作，SPI/EOT 与 EXTI 回调更新同一对象。配置指向原 DMA 缓冲 |
| SBUS UART | `sbus_uart` 与 `sbus_uart_config`。环形缓存的游标、IRQ 通知、重启及统计各一份 | `sbus_uart_register` 绑定唤醒，g3rc 经 `read/stats` 取数。首次读取及错误恢复仍在消费线程启动 DMA |
| RS485 | `rs485` 与 `rs485_config`。两套独立事务共用已换算的时限和通知绑定 | `rs485_register` 绑定唤醒与接收时钟，原 `begin/take/cancel/status/ready/reject_response/rx_ms` 入口走自身 Ops。USART2/3 的 DMA 缓冲、时间戳和异常状态按通道隔离 |
| RTT Transport | `rtt` 与 `rtt_config`。通道、容量及流量计数集中持有 | `rtt_transport_register` 在 D2/ECC 可用后初始化 SEGGER 控制块。单一使用者经自身 `write/read/stats` 操作，发送整帧或丢整帧 |
| O01 Telemetry | `telemetry` 与 `telemetry_config`。相位、帧缓存、时基与断点状态各一份 | `telemetry_register` 绑定发送、周期计数并写入固件身份。观察线程经自身 `poll` 推进。对象引用原 `telemetry_system`，计数和 SWD watermark 共用该存储 |

五个对象的类型及自身 Ops 在对应 H 文件，实例与常量配置、Ops 表存于各自 C 文件。原 DMA/RTT 缓冲由既有链接段持有。硬件 ISR 保留局部接合，调用内部实现维护同一资源。启动注册先于线程运行，BMI088 的延时、检测与 DMA 启动仍在 g3imu 内执行。四个 APP 的固定读写类型、长度和对齐要求已直接写入 H 文件。

## R-A02 观察周期与计时注入

`app_init.c` 将 `telemetry_poll` 传给 `app_observer_register`，将 `dwt_get_cycles` 传给 `telemetry_register`。Observer 周期经私有指针推进 O01，`telemetry_poll` 转到自身 Ops，时标及取样耗时从 Telemetry 私有周期计数指针读取。耗时继续用无符号周期差。注册时验证必需绑定，保持 G3.2 的质量语义、V1 schema、RTT 帧行为、固件身份与 OpenOCD watermark。

真实调用证据含 Debug/Release 反汇编、自身 Ops 局部符号、宿主装配失败及观察周期夹具。阶段 R.1 待 Dot 定向复验，工作区未提交。实机事项沿用 G1～G3 和阶段 R 清单。

[关闭矩阵](R_1_ARCHITECTURE_CLOSURE_MATRIX.csv) · [测试报告](R_1_TEST_REPORT.md) · [复验索引](R_1_DOT_REVIEW_INDEX.md)
