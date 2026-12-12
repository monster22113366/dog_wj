# G1～G3 源码架构重构报告

阶段 R 以 G3.2 开发提交 `94abbf61fb9598ab726de47a0a5cbf439fb5e849` 为对照。G3.2 仅修改了 O01 主机分析、专项测试及报告。冻结前核对了 Dot 的 249 项指纹，MCU 源码和配置逐项一致。阶段 R 的修改留在工作区。

| 范围 | 实际迁移 |
|---|---|
| 初始化与线程 | `app_init.c` 集中绑定；`APP/thread` 保留 X-Macro 并分开创建和就绪；无状态周期计算迁入 `Component/periodic` |
| Motor | 单 C/H 包含配置、零位、控制策略、运行数据及两路事务；公开完整快照和目标请求接口。IM6014 使用逻辑通道，RS485 私有保存两路对象 |
| Attitude | 保留 BMI088 事件及时间语义，APP 保存滤波状态、工作快照和发布快照；BMI088 实现通过函数指针绑定 |
| Remote | 合并 SBUS 遥控业务逻辑，保留解析器、配置、失联、急停及发布快照； UART 环形缓存始终由 BSP 持有 |
| Observer | 独立观察线程，调用 APP 的读接口更新 O01 镜像；外部符号、V1 配置、schema 和捕获 watermark 兼容 |
| 中断 | 共用 UART 错误入口移入 BSP 平台接合。UART5 错误分给 SBUS，其余走 RS485 的句柄匹配 |

Motor 先用纯编码函数生成限幅后的帧，再在原子保护区内检查授权并调用已绑定的 IM6014 提交能力。这样保留编码后到 DMA 提交前的 STOP 检查。Attitude 与 Remote 的通知仍进入同一个 Motor 安全决策路径。

Observer 将线程统计保存在私有 Runtime，以 100 Hz 发布一致快照和原有 SWD 镜像。G1 自测探针继续按 500 Hz 累计。外部看到的统计值反映最近发布，线程栈、优先级及周期间隔维持原配置。

[架构标准](ARCHITECTURE_STANDARD.md) · [接口](MODULE_INTERFACE_REFERENCE.md) · [所有权](DATA_AND_RESOURCE_OWNERSHIP.md) · [测试报告](GATE_R_TEST_REPORT.md) · [Dot 复验索引](REFACTOR_DOT_REVIEW_INDEX.md)
