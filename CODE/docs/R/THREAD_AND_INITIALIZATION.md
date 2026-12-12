# 线程及初始化

| 线程 | 优先级 | 栈 | 时间片 Tick | 驱动方式 |
|---|---:|---|---:|---|
| g2ctrl | 4 | DTCM 3072 B | 1 | 2 ms 绝对截止 |
| g3rc | 6 | DTCM 1536 B | 1 | 输入事件，5 ms 最长等待 |
| g2bus | 8 | DTCM 2048 B | 1 | Epoch、线程及 IRQ 事件。活动事务 1 Tick 超时检查 |
| g3imu | 10 | DTCM 3072 B | 1 | DRDY/SPI 完成事件，2 ms 最长等待 |
| o01 | 20 | AXI 2560 B | 1 | 10 ms 绝对截止 |
| g1probe | 5 | DTCM 1024 B | 1 | 仅 G1 自测，2 ms 及 FPU 检查 |

注册以 [实际 app_thread.def](../../USER/APP/thread/app_thread.def) 为唯一来源。控制和观察仍对 Tick 回绕使用无符号运算，并跳过过期周期，统计漏期。

1. Reset、S01 ECC/MPU/缓存/时钟及 CubeMX 的 GPIO、DMA、串口、SPI 初始化按原顺序运行。
2. `app_init_start` 初始化 RTT 和遥测，建立 RT-Thread 定时与调度，执行获选启动自测。
3. 依次注册 IM6014、Motor、Attitude、Remote、Observer。Event 已创建后绑定 RS485 与 UART5 唤醒。
4. 创建全部静态线程，然后设为就绪。注册或就绪失败进入 `Error_Handler`。
5. 初始化 Idle，启动调度。g3imu 在线程内执行 BMI088 延时、检测及配置；g3rc 首次读时建立 UART5 RX DMA；g2bus 是唯一能提交电机线路事务的线程。

启动使用 CubeMX USER CODE 区的单一 APP 入口。SysTick、向量和中断 RT-Thread 入出栈沿用原实现。
