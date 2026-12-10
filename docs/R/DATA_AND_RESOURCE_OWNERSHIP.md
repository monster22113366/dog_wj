# 数据与资源所有权

| 数据或资源 | 写入者 | 读取或消费方式 |
|---|---|---|
| 最新目标及折叠请求 | Motor 公共接口按原临界区更新 | g2ctrl 取邮箱及同批反馈后读取评估时间 |
| RS485 事务与 RX 时间 | g2bus 管理通道 0/1，USART/DMA ISR 仅更新硬件事件及时标 | g2bus 通过 IM6014 `take` 解码并发布 |
| 控制输出及 STOP 证明 | g2ctrl 发布控制快照，g2bus 记录发送/回包 | Motor 读接口按来源保留各自年龄和掩码 |
| STOP epoch 与急停 | Motor 受控接口及线程在 IRQ 屏蔽区更新 | g2bus 检查，编码后提交前再次检查 |
| BMI088 SPI2、CS 和 DMA | g3imu 唯一事务所有者。DRDY ISR、SPI EOT 和中止回调执行短硬件操作 | 同一线程读取样本，转换、预测、修正并发布姿态 |
| UART5 环形接收 | BSP DMA 写入，UART/DMA ISR 发布位置和时刻 | g3rc 唯一消费者，负责协议重同步、超时和本地安全通知 |
| RTT | o01 负责上行，自测时负责下行。HOST/SWD 各自推进对侧游标 | 完整帧发送或整帧丢弃，身份及 watermark 沿用 |
| O01 镜像 | Observer 通过 APP 公开读获取，按组更新 | JSON 生成代码与调试器读取镜像 |

Motor 的 `bus_event` 接收 IRQ、控制发布和安全撤销通知。Attitude 与 Remote 各一个私有 Event，分别处理采集或串口事件。Event 不存储业务数据。保留现有单槽邮箱、短时调度临界区、D2 非缓存 DMA 缓冲及硬件屏障。共用 `HAL_UART_ErrorCallback` 对 USART2/3 与 UART5 分流，其他单一所有者回调仍在各 BSP。

源码可验证中断屏蔽范围与资源生命周期。临界区时间、抢占叠加及线程栈高水位待实机测量。
