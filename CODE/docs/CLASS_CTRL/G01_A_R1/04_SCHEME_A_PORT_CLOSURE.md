# 选定参考路径

锁定 65859eba93bc6dfc758f379b8981bb044415b166，main.c 的 --adaptive-policy explore 同时设置 explore=1、policy_v2=1。contact_trot 在选速时优先 explore_speed，故互斥的 trot_capacity 不执行；提交时优先 explore_commit，故 adaptive_commit 只属于 legacy 对照。features=31 启用 cadence、duty、foothold、clearance、protect。

| 实际启用逻辑 | 本次对应 | 适配及依据 |
| --- | --- | --- |
| exploration.c explore_speed / finish_cycle | src/scheme_a 原始函数 | 使用真实估计速度、上拍分配及本机关节/足跟踪，保留两整周期资格、候选前沿、退让及冷却 |
| explore_gait.c explore_commit | 原函数及 bridge | 保留起摆提交时机、频率/占空比/净空插值、延迟及擦地反馈 |
| explore_gait.c explore_landing | plan.launch + scheme_horizon | 保留实测周期推算 stance、swing+.5×stance×placement、速度误差反馈。Go2 .410 m 圆形伸展界替换为闭链 IK 路径检查；落点转 H/W，负速反射，附加 yaw 切向预测 |
| motion_evaluation.c / speed_protection.c | 原函数 | 分配可控残差、力矩占用、可达/速率/滑移、姿态风险进入速度保护，不伪造接触真值 |
| support_observation / wrench_components | bridge + 原 wrench_components | 从本拍 J、估计足、反馈载荷和上拍分配构造观测，移除 mjModel 查询 |
| contact_trot RECOVER / STOP | 既有 plan 状态局部完善 | 真实载荷与静稳 .2 s、一次重试、成功后清计数、严重失控转 FAULT；避免第二套模式机 |
| contact_leg + c1 | 原轨迹/DLS 保留 | 下探、释放、早触、加载，新增收敛与控制域检查 |
| qp allocator | 原 contact_qp | 仍是有限候选凸包及32轮预算，重验旧参考候选的当拍约束 |

明确替代范围：Go2 的自动 body_height 曲线不覆盖用户绝对高度命令；不复制实验固定 gait_sample 菜单、探索运动性能上限或未参与 explore 的 trot_capacity/trot_schedule。危险姿态判据与真实接触质量由公共三级健康管理处理。目标机器人伸展余量与闭链分支不能借用 Go2 长度。代码中 scheme_a 的 robot.h 是私有类型兼容声明，MuJoCo 仅余不使用的前置类型声明，不链接模拟器。

持续对照在 explore_reference.py 中以4000拍完全相同观测驱动锁定原函数和移植函数，逐拍比较 cap、candidate、mode、hz、duty、clearance。另有 r1.c 对正向、反向、零速和分配失能驱动6000拍探索及退让，pipeline 验证前后/yaw/组合命令、接触释放加载及收步。上述是软件输入回放，不能证明 Go2 与闭链机器狗的动态效果相同。
