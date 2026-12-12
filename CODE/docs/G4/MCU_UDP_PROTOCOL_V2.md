# dog_wj MCU UDP V2

本版保留 V1 遥控补充版的消息类型、端口、字段位置和长度。V2 更新起立目标、下蹲、接管及撤权语义。固件只接受 `version=2` 的 TARGET。协议用于专用 USB 网段，boot ID、session ID 和序号提供代际及重复包检查，网络身份认证与加密不在此协议内。

## 传输与编码

| 层 | 配置 |
|---|---|
| USB | CDC ECM，Full Speed |
| 网络 | 私有 IPv4 子网 `192.168.77.0/24`，MCU `192.168.77.2:50000`，主机 `192.168.77.1:50001`，无网关 |
| STATE | MCU → 主机，250 Hz，每帧 169 B，payload 149 B |
| TARGET | 主机 → MCU，控制期间 50 Hz，每帧 76 B，payload 56 B |
| 底层控制 | 500 Hz，2 ms |
| 编码 | 一个 UDP 数据报一条消息，紧密排列，小端整数，IEEE 754 binary32 |

公共消息头为 20 B。所有偏移以 UDP 负载首字节为零。

| 偏移 | 类型 | 字段 | 值或语义 |
|---:|---|---|---|
| 0 | byte[4] | magic | ASCII `SMC1`，`53 4D 43 31` |
| 4 | uint8 | version | `2` |
| 5 | uint8 | type | `1` STATE，`2` TARGET |
| 6 | uint16 | payload_len | STATE 为 149，TARGET 为 56 |
| 8 | uint32 | seq | STATE 按启动周期递增，TARGET 按会话递增，回绕跳过零 |
| 12 | uint32 | mcu_boot_id | 每次启动取 STM32 硬件 RNG 的非零值，TARGET 必须回填 |
| 16 | uint32 | host_session_id | 主机接管选择本次 MCU 启动内未使用的非零 ID，STATE 回显当前绑定，未绑定填零 |

非零新序号要求 `0 < uint32(seq - last_seq) < 0x80000000`。一个会话的首次 TARGET 可采用任何非零序号。未取得合格随机数前不发布 STATE 或接受 TARGET。MCU 经 HSI48 就绪、RNG 状态检查及限频复位获取非零值，故障通过 O01 `network_boot` 观测。USB 重连保留本次启动 ID，MCU 复位或完全断电后重新采样。32 位随机编号存在碰撞概率，服务于旧包隔离。

## STATE

| 偏移 | 类型 | 字段 | 含义 |
|---:|---|---|---|
| 20 | uint64 | sample_time_us | MCU 单调快照时间，单位 μs，实际分辨率 1 ms |
| 28 | uint32 | max_sensor_age_us | 快照中最旧必需关节或 IMU 观测的年龄，缺失为 `UINT32_MAX` |
| 32 | uint32 | ack_target_seq | 当前绑定最近接受的 TARGET.seq，未接受填零 |
| 36 | uint32 | fault_bits | 当前故障位图 |
| 40 | uint16 | joint_valid_mask | 低 12 位分别表示该轴 q 和 dq 同时有效，高 4 位为零 |
| 42 | uint8 | imu_valid | 两组 IMU 观测均有效为 1，其余为 0 |
| 43 | uint8 | mcu_mode | Motor 发布状态映射后的协议模式 |
| 44 | float32[12] | q_rad | 关节输出轴模型角度，rad |
| 92 | float32[12] | dq_rad_s | 关节输出轴模型角速度，rad/s |
| 140 | float32[3] | omega_body_rad_s | 机身坐标角速度，rad/s，安装变换后的 gyro 减 ESKF bias |
| 152 | float32[3] | gravity_body | 机身坐标单位重力投影 |
| 164 | uint8 | remote_mode | 0 Passive，1 Stand，2 Policy。失联或映射未核准时为 0 |
| 165 | float32 | vx_ref | 前进方向速度参考，m/s。失联或映射未核准时为零 |

轴顺序为 FR、RR、RL、FL，每腿为 roll、hip、knee_motor。机身坐标为 X 前、Y 左、Z 上，水平静态的重力投影约为 `[0, 0, -1]`。无效观测的值填零。偏移 165 的浮点数按字节搬运。主机应先读有效位。控制快照的关节年龄来自快照产生时的控制反馈时间加后续经过时间。IMU 使用两个传感样本的年龄。MCU 在各自时域求年龄后归并，单调网络时钟不依赖 O01 DWT。

| mcu_mode | 含义 |
|---:|---|
| 0 | 禁能 |
| 1 | FOC 零力矩进入、起立中或仍在等待关节到位 |
| 2 | 站稳就绪，MCU 已确认关节满足配置的到位和安全许可。整机动力学稳定性须实测 |
| 3 | 已进入策略控制 |
| 4 | 正常下蹲或折叠保持，驱动仍可输出保持力矩 |
| 5 | Motor 故障状态或急停 |

| fault_bits 位 | 含义 | fault_bits 位 | 含义 |
|---:|---|---:|---|
| 0 | 急停 | 5 | 供电异常 |
| 1 | 指令超时 | 6 | 过温 |
| 2 | 关节反馈失效 | 7 | 实际行程保护 |
| 3 | IMU 失效 | 8 | 控制周期超期 |
| 4 | 电机故障 | 9–31 | 保留为零 |

断线、网络撤权、遥控失联及轨迹故障的具体原因通过 RTT 查看。ACK 只表示 Motor 接口接受请求，不指示驱动或机械动作完成。最终模式以 Motor 状态为准。

## TARGET

| 偏移 | 类型 | 字段 | 含义 |
|---:|---|---|---|
| 20 | uint32 | state_seq_used | 引用有效、成功提交发送的近期 STATE，Mode 0/3 可填零 |
| 24 | uint8 | mode_request | 0 禁能，1 起立并保持，2 策略，3 正常下蹲 |
| 25 | byte[3] | reserved | 全零 |
| 28 | float32[12] | q_ref_rad | 输出轴模型坐标绝对目标，rad，均须有限 |

| 请求 | q_ref | 处理 |
|---|---|---|
| 0 | 全零 | 立即撤权，推进 STOP epoch。尝试发布最终 ACK 后解绑 |
| 1 | 12 轴最终站立目标 | 新会话须从已校准且确认电机处于 STOP 的禁能状态申请。同一目标刷新时效，改变锁存目标会被拒绝 |
| 2 | 12 轴实时目标 | 首次须已就绪且遥控为 Policy；后续目标走既有多轴同步限速、限位、耦合与 PD |
| 3 | 全零 | 遥控为 Passive 时沿本地 fold_q 轨迹趋近折叠并保持，继续受会话和本地保护约束 |

V2 的折叠模型原点要求经标定的 12 个 `fold_q` 均为零。默认配置的零值只是占位。MCU 完成真实机械零位标定及两路反馈检查后才允许联网控制。

## 会话时效与控制权

1. 上电发布禁能 STATE。主机读取 boot ID 后选择新 session ID，使用关联近期 STATE 发出 Mode 1。每次只绑定一个会话。接收端只绑定配置的主机 IP 和 UDP 源端口。
2. Mode 1 引用必须包含全 12 轴有效控制快照，Mode 2 还要求有效 IMU。最旧必需观测 `引用帧的观测年龄 + 当前 Tick 距快照 Tick 的间隔` 上限为 40 ms，等于上限仍有效。发送端用 16 个条目的窗口，只记入成功提交 USB IN 的 STATE。ARP 等待、发送背压和链路变化清除或跳过相应引用。Motor 接受时再次扣除排队时间。
3. 有效命令最大间隔 60 ms，超过时 STOP。非法版本、无效字段、错误启动号、会话号、旧序号、陈旧参考或 Motor 拒绝均不刷新看门狗。Mode 0/3 也须满足当前会话、非零递增序号和 Motor 本地许可。
4. 遥控 Stand→Policy 只在已就绪的受控 Stand 开放不超过 60 ms 的接管过渡，同时继续原命令时效。上位机应先读到 `mcu_mode=2` 与 `remote_mode=2`，随即发送新 Mode 2。尚未就绪、缺少姿态许可或超时均禁止进入策略。Passive 允许正常下蹲。失联和急停触发 STOP。
5. 拔插、reset、取消配置、挂起及 ECM alt 失效撤销授权。链路恢复增加连接代际，保持 MCU 原 boot ID。超时或安全撤权退休当前 session。每次 MCU 启动最多记忆 128 个已使用 session ID，容量耗尽保持禁能接管，冷启动进入新代际。连接代际和会话独立。未获得网络控制的台架不会因空闲 ECM 断链触发 STOP。
6. 完成折叠保持后，主机发 Mode 0 停止保持。链路可用时，禁能或故障状态可带最终 ACK，随后 STATE 的 session/ACK 清零。阻塞 60 ms 后直接清理会话。主机须先停止自身周期发送再交由另一个 UDP 监听进程发送 Mode 0。物理停机须看驱动反馈并按实机手册验证。

## 黄金报文与复验

[UDP V2 黄金报文](udp_v2_golden.json) 逐字节给出 169 B STATE 及 76 B TARGET，包括 64 位时间 `5000000000 μs` 和偏移 165 的 `-0.375 m/s`。样例使用 V1 补充版的关节向量和版本 2，TIME 和序号为固定测试数据。实机 TARGET 必须从当前 STATE 提取 boot ID、seq 和会话时效。

```sh
python3 -B tools/tests/test_g4.py
python3 -B tools/network/mcu_udp_v2.py --help
```
