# G4 接入准备度

软件对接点已统一为 `app_motor_read/write`、`app_attitude_read`、`app_remote_read`。G4 应读取各自一致快照及质量字段，在形成 STATE 时使用所需来源的真实采样龄。Motor 的原始总线反馈和控制发布有独立时域。停止沿用 Motor 的显式禁能与急停路径，授权恢复仍需有效新目标和明确使能。

历史 UDP V1 文件里的起立、策略和状态枚举与已批准的 Disable/Stand/Motion/Crouch 语义有差异。开始 G4 前需确定版本、控制请求与状态编码，尤其 Mode 1/2 均使用绝对关节角，Mode 3 保持本地下蹲语义。还需冻结会话 ID、引用时域、40/60 ms 时效、ACK 与实际执行的区分、链路断开撤权、旧目标处置。当前 O01 累计 DWT 允许断点，尚不能作为跨会话网络时基。

Dot 原调查记录了 PA11/PA12 的候选 USB FS 连接。板级 VBUS、电源、时钟及总线并行仍待测。G4 的 USB 核心、ECM、lwIP 线程所有权与有界资源另行审核。工程内暂没有 Network 空模块、USB 中间件或 UDP 编解码实现。阶段 R 的下一关为 Dot 独立源码和功能对照审核。
