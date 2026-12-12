# HW-R01 整改报告

## FOC 进入

合法启动许可先进入 Motor 状态 `MOTOR_ENTER_FOC=10`，保留原业务模式和会话。不变更 UDP V2 模式和字段，STATE 继续报 RISING。两路独立推进，各轴只发送整数零力矩 FOC。未确认轴的健康 STOP 回包维持位置参考时效，FOC 匹配及 ACTIVE 可信时标仍分开。已经确认过的轴再次返回 STOP，立即走原错误模式处理。当前授权代际的全轴 FOC 回包必须有效、新鲜，且姿态仍在核准边界内，下一控制拍才开始 PD 和五次轨迹。Mode 1 续租只刷新时效，进入期间拒绝 Motion 和正常下蹲接管，遥控撤权仍可立即 STOP。

接收仅消费当前 STOP epoch 的 FOC 事务。撤权清确认历史，优先取消在途 FOC。原静默窗口和协议 ID 检查继续生效。IM6014 无事务序号，同 ID 合法延迟帧仍依赖物理时延与事务隔离。过渡窗口 `foc_enter_ms=40` 为整机初值，未实机核准。6 Mbit/s、8N1 下请求加回包约 76.7 μs，单事务硬期限 240 μs，单路 6 轴在事务上界下为 1.44 ms 加调度和线路切换开销。40 ms 对应最多 20 个理想控制拍，最终取值需测量最晚确认、丢帧和不均衡分布。

## UDP 启动代际与诊断

RNG 暂保留为唯一非零 boot ID 来源。备份域需要已确认的独立后备供电和持久化规则，UID 与计数器在完全掉电后无法证明新区分。V2 继续保留旧包校验、同一 MCU 启动内 USB 重连保持 boot ID、不同启动重新采样。Network 每拍执行有限查询。HSI48 就绪后重置并启用 RNG，历史或当前异常均拒绝读取，连续无有效数据时最多每 20 ms 复位一次，USB 和 Motor 独立运行。

O01 新增 `motor_foc_entry` 与 `network_boot`。前者记录状态、实际提交和解码模式、逐轴确认、过渡时间、原因、STOP epoch、线包整数力矩。后者记录 boot ID、来源、状态、上次错误、重启计数和 TARGET 拒绝原因。实际目标和控制力矩仍从原有 Motor 组观察。O01 继续由 Observer 非阻塞采集。既有 G4.1-O01-01 保留。

## 现有控制限制清单

| 项目 | 数值与单位 | 层及生效条件 | 依据与处置 |
|---|---|---|---|
| 输出轴力矩 | 每轴 `torque_limit` N·m，正式值待核准 | Motor 主动控制 | PD 物理限幅 |
| 最终线包力矩 | 转子 2560 counts/N·m，int16。每轴向内取整 | Motor、IM6014 编码 | 保证四舍五入后的整数不会越过物理限幅 |
| 目标角及机械边界 | 每轴 soft/hard min/max，rad，待核准 | APP/Network 接管及 Motor 运行 | 目标裁剪独立于实测硬限停机 |
| 髋膝耦合 | 每腿 `hip_weight*q_hip + knee_weight*q_knee` 区间，待核准 | 十二轴 Motor | 机构组合边界，区别于单轴限位 |
| 实际速度与目标变化率 | 每轴 `speed_limit`、`target_rate` rad/s，后者不高于前者 | Motor | 实测速度故障与指令限斜率分别生效 |
| 温压及设备故障 | `driver_max_c`、`winding_max_c` °C、`voltage_min/max` V，正式值待核准 | Motor | 驱动故障、警告、watchdog 与编码器失效检查 |
| 起立、下蹲、到位 | 起立 2000 ms、settle 100 ms、travel grace 1000 ms 候选。下蹲时间、速度和位置容差由 Profile 核准 | Motor 轨迹 | 实际位置、速度及参考达到目标后开始连续计时 |
| 校准和位置参考 | `stable_ms > feedback_age_ms`，另有 `fold_timeout_ms`、`fold_motion` rad、`fold_speed` rad/s 待核准 | 上电 STOP、Motor 连续性 | 真实、全轴、稳定反馈和单次零位 |
| 状态时效 | 编译初始反馈窗 6 ms，IMU 8 ms，遥控 100 ms | Motor、Attitude、Remote | 独立源时效和必要批准配置，姿态阈值及遥控映射待验 |
| 遥控输入 | 353/1024/1695，档位 700/1350，急停迟滞 1360/1158，稳定 3 帧，死区 0.12，速度 0.5 m/s，候选映射未核准 | Remote | SBUS 输入标定和许可 |
| 通信窗口 | 引用 40 ms，指令 60 ms，事务 240 μs，异常静默 250 μs，DMA abort 1 ms，等待 TC 3 ms | Network、Motor、RS485 BSP | 新鲜度、物理事务超时和恢复隔离 |
| 进入 FOC | 整机候选 40 ms | Motor 新增状态 | 等待有限，安全及租约可提前停止 |
| 主动运行时间 | 正式路径无固定运行时长 | Motor、Network | 持续合法目标维持现有租约 |
| 会话数和恢复 | 每 MCU 启动 128 个已用 session，STATE 历史 16 项 | Network | 现有封闭容量避免旧 ID 复用。频繁断线重接可能耗尽。移除上限需另定主机代际契约 |
| 单轴台架 | 0.10 N·m、0.50 rad/s、折叠零位两侧各不超过 0.05 rad | 仅 `G2_SELF_TEST` 的 `bench_only` | 独立台架保护 |

本轮增加进入 FOC 的时间窗口，既有控制限制未调整。正式 Profile 的电机映射及物理参数继续待实机核准。
