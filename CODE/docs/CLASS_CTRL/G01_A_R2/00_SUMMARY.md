# G01-A-R2 基础软件收尾

2026-12-13，开发方自测完成，等待 Dot 对固定源码指纹独立复验。三项软件缺陷均为 FIXED；此状态不代表独立关闭或硬件准入。

| 对象 | 结果 |
| --- | --- |
| R1-PORT-FEEDBACK / P1 | 每次快照重建瞬时风险，保留 Explorer 历史、持续判据和恢复过程 |
| R1-GATHER-DWELL / P2 | 每次进入 GATHER 清除旧稳定时间；中断清零，退出清零 |
| R1-DIAG-OFF / P2 | 内部停机重置后恢复本拍 tick、now_us、epoch；阶段有效位仍为零 |
| 自动零位校准 | VERIFIED_NO_CHANGE，补充断线恢复不得重校零回归和模型坐标契约 |
| 机械参数及控制域 | 冻结，默认参数初始化内容与独审冻结源码一致 |

启动时 HEAD 为 `72b957ca002649a0652e89310c5fe647d8c880f4`，分支 class_ctrl。独审冻结源码与本轮开始时 CODE 受检源码一致，详见 [baseline.json](evidence/baseline.json)。没有恢复或覆盖先前开发成果，没有 Git 暂存或提交。最终版本由 [SOURCE_SHA256SUMS](evidence/SOURCE_SHA256SUMS) 标识，不能仅凭相同 HEAD 识别未提交源码。

三项原始夹具修改前均复现，原始程序和历史数据保留；修复后增加正确行为断言，另做持续风险、恢复、多轮收步、输入失效和 O01 帧级验证。原28步离线验收、四档 ARM 构建、独立 C11/C++ API 均通过。冻结 B 消费者在 CODE/build 内构建，5秒受载起立和20秒近站姿支撑均通过，未修改实际 mujoco_sim。

本轮只改三处控制行为及诊断修订号，保留 KF、QP、运动学、ESKF、Motor 和 RTOS 架构。`DW_DIAG_REV=2` 是语义修订，不改变布局、函数签名、DW_ABI、控制域或 O01 wire schema。B 接入说明见 [诊断及后续联调](05_SIMULATION_ITERATION_READINESS.md)。

低位起立膝关节越界、NUM-PENDING 动态姿态误估、RR Static 失信和 TROT 连续交换支撑留待 G02。未连接硬件；500 Hz、栈水位、轴映射、安装与真实动力能力仍待核准。构建成功和离线测试不构成硬件验证。
