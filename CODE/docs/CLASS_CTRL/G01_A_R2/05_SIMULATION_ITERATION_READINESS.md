# G02联调准备与B端发布说明

公共C11核心继续支持独立CMake add_subdirectory和target dw_control_core。DW_ABI=1、DW_DOMAIN_REV=1、函数签名、静态上下文布局、轴序及物理单位不变。必要参数仍集中在dw_default_params，本轮默认物理/机械/增益参数未调整。

## 诊断契约修订2

`DW_DIAG_REV=2` 修复OFF语义，B端重新编译即可，无结构体适配。每次ctrl_step的diag.tick/now_us/epoch为该输入身份，包含正常DISABLED、重复OFF和LOWER完成。valid_stages只表示本拍真正完成的FK/contact/KF/L1/L2/L3（位1…6），OFF为0，observations为0；不能因身份有效而把阶段数据视为有效。显式ctrl_reset/ctrl_init没有输入拍，身份为0。消费者只读取掩码允许的算法值。

O01 wire schema和fingerprint本轮不变，既有身份字段已经覆盖该数据。组8、13、14、15带tick/now_us/epoch/valid_stages，组16/17沿用其既有tick/epoch及各自来源字段，不凭缺省时间制造同步。帧头是遥测发送/调度时间，可能不同于采集快照now_us；跨组对比先匹配控制tick/epoch，异步反馈另看source_us及有效位。本轮C断言检查内部diag与APP快照同拍身份，Python实际解码核查线上字段。其他R1诊断的单位、IK状态、transfer、guard、KF创新与QP物理能力语义继续见[已发布R1契约](../G01_A_R1/11_CONTROL_DOMAIN_AND_DIAGNOSTICS.md)。

这是向B发布的CODE侧版本化契约，未改B工程，未向其他人发送消息。B不需要复制内部算法来获得诊断，应直接使用ctrl_get_diag及有效位。自动零位与模型折叠初始化见[校准契约](03_ZERO_CALIBRATION_CONTRACT.md)。

## 冻结和下一阶段

| 保留研究项 | 当前范围与后续证据 |
| --- | --- |
| 低位起立膝关节越界 | 不能以近站姿通过代替低位起立；G02以动画、关节/参考/域及交接曲线定位 |
| NUM-PENDING动态姿态误估 | 现有ESKF与保护不动，需冻结IMU序列重放并分离陀螺预测/加计校正 |
| RR Static失信 | 记录负载代理、速度创新、接触可信度与支撑演化，避免调阈值掩盖根因 |
| TROT无法连续交换支撑 | 先可靠站立，再分析guard、身体参考、QP能力与收步恢复；不删除起摆守卫 |

本轮机械参数冻结，不重标质量/惯量、不补电池质量、不改电机动力学、不拟合pad、不放宽关节域。真实安装方向、杆臂、十二轴映射/方向/零位、物理参数、500Hz、栈水位、总线时序与真实运动能力仍待实机核准。mount_verified和默认单轴Profile未更改。

后续使用本目录SOURCE_SHA256SUMS标识源码、offline.json标识ARM产物、simulation/summary.json标识消费者二进制/实际动态库/配置，固定版本后再由Dot独立复验。不会以本轮结果提前关闭G02研究项或G04硬件事项。
