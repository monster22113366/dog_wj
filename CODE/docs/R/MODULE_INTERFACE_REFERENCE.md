# 模块接口与依赖绑定

所有 APP 读写在完成注册后从线程调用，提交准确类型和完整 `sizeof`。成功返回字节数。错误返回负值，当前接口没有返回零的成功分支。Motor 读缓冲区使用对齐的 `app_motor_observation_t` 对象。

| APP | 固定配置 | Manager | Runtime | 公开读写 |
|---|---|---|---|---|
| Motor | `motor_config`，12 轴默认未映射 | 策略、目标、反馈、零位、控制发布、本地许可、STOP 状态 | 唤醒事件、STOP epoch、总线游标和统计 | `app_motor_read` 读 `app_motor_observation_t`；`app_motor_write` 接收 `app_motor_request_t` |
| Attitude | `attitude_config`，候选 XYZ 映射与未核准倾角 | ESKF 工作状态、样本关联、工作数据和发布快照 | BMI088 唤醒、已建立的 CPU 频率 | `app_attitude_read` 读 `app_attitude_snapshot_t` |
| Remote | `remote_config`，候选 ET07 `verified=false` | SBUS 解析器、模式、急停、速度与最新快照 | SBUS 唤醒 | `app_remote_read` 读 `app_remote_snapshot_t` |
| Observer | `observer_config`，2 ms 自测与 10 ms 观察周期 | 已发布系统统计 | 自测与观察统计 | `app_observer_read` 读 `app_runtime_stats_t` |

`app_motor_write` 接收模式、观测引用年龄、明确使能位及 Mode 1/2 的十二轴绝对弧度。无效数据或长度返回 `-EINVAL`。授权、时效或当前模式拒绝时返回 `-EACCES`。成功只表示最新值邮箱已接收。禁能立即推进 STOP epoch。校零仍走 `app_motor_confirm_folded`，急停走 `app_motor_emergency`，本地通知走 `app_motor_attitude`、`app_motor_remote`。

| 装配用途 | 实际绑定 |
|---|---|
| IM6014 字节事务 | `im6014_register` 绑定 `rs485_begin/take/cancel/reject_response/ready/status/rx_ms`，通道 0/1 对应 USART2/3 |
| Motor 事务 | `app_motor_register` 绑定 `im6014_begin/take/cancel/status`、HAL 毫秒时钟和 DWT；`rs485_init` 绑定 Motor 唤醒及 RT Tick 接收时钟 |
| Attitude | `app_attitude_register` 绑定 `bmi088_start/poll/stats`、Motor 姿态许可更新、HAL Tick、DWT、CPU 频率；线程提供延时及完成唤醒 |
| Remote | `app_remote_register` 绑定 `sbus_uart_read/stats`、Motor 遥控许可更新及 HAL Tick；`sbus_uart_init` 绑定 Remote 唤醒 |
| Observer | `app_observer_register` 绑定 Motor、Attitude、Remote 公开读、RTT 统计与自测读取、HAL Tick 及 DWT |

`im6014_encode_limited` 是独立编码接口。调用者持有帧直至 `im6014_begin` 返回，RS485 同步复制到私有发送缓冲。开始、DMA 完成、USART TC、收到有效响应、驱动反馈 STOP 是独立观察结果。`take` 提供有效反馈的接收时刻，协议 CRC/ID 失败由 Component 通知 BSP 安静恢复。
