# Gate G4.1 离线测试报告

**定向离线验证通过。** 电机和 USB 相关运行用例使用主机替身。机械姿态、实体 STOP 及硬件时序留待实机。

| 检查 | 结果 |
|---|---|
| G4-01 | 普通构建路径验证默认 Profile、未接收、部分在线、过期、错误模式、运动中反馈、稳定后自动校零和保持禁能。成功后急停、USB 重连、掉线恢复和冷启覆盖零位生命周期。Dot 的 Motor→IM6014→RS485→HAL 夹具以真实双路 STOP 帧完成校准 |
| G4-02 | 原 Dot 的 8 ms 快照冻结刺激在整改前输出模式 2，整改后输出模式 1，两个版本均拒绝引用失效快照。定向用例另覆盖单轴、全轴、边界、回绕、恢复及真实故障优先 |
| G4-03 | 原 Dot 两包刺激从 ACK 后退休变为正常起立并消费一次。定向用例覆盖五包、目标非法、STOP、断链、急停、许可失效、旧包及两路 STOP |
| 历史回归 | G1～G4 主机回归、相关 UBSan、ESKF 原合成试验、G3.2 DWT 断点与缺 System 帧检查通过。八组历史 Dot 夹具结果一致，完整链路去掉过时的人工校零调用。O01 按新 schema 对照旧字段，验证新增校准组 |
| 安全与 ABI | 九项历史缺陷回归通过。UDP 169/76 B 黄金报文、六种模式、正常轨迹与 STOP 回归通过。支持的协议频率和单线程架构延续 G4 |

| ARM 构建 | Flash bin B |
|---|---:|
| Debug | 173632 |
| Release | 87080 |
| OnlySelfTest | 174040 |
| SelfTest | 177616 |
| SelfTest-Release | 89456 |

ELF/MAP 检查了链接脚本、Cortex-M7 hard-float、分区、栈符号以及 OTG 向量。Debug 反汇编包含 Motor 策略和 `calibrate`，Release 将策略和校准内联到 `control_step`。两档普通 ELF 均未链接单轴人工确认入口。Release 保留既有未链接 RT-Thread 路径的编译警告。动态栈及硬件时序待测。

CubeMX 6.14.0 隔离重生成、恢复既有供电补丁和 Debug/Release 重建通过。两档的 HEX、Flash bin、O01 schema 和生成 C 源码分别与最终工程逐字节一致。用例、日志和制品见 [Dot 复验索引](G4_1_DOT_REVIEW_INDEX.md)。
