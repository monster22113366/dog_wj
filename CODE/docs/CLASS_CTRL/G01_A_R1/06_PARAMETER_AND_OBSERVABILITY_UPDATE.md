# 公共参数与诊断

position_gain 与 velocity_gain 为 W 各轴力反馈的 N/m、N·s/m，默认XY等效原质量倍64/16。angle_gain 为 H 角误差 N·m/rad、rate_gain 为 H 角速 N·m·s/rad，输出旋回W。first_moment 为四腿约简重力势首矩 kg·m，顺序载体(y,z)、近端(x,z)、远端(x,z)，与实例机器人参数绑定。branch_margin 为CAD装配连通域的角裕量 rad。arrival_error、arrival_speed、settle_s、transfer_s、transition_timeout_s 均被起趴流程实际消费。scheme_a_explore 默认 true，false 只用于保留 legacy 自适应数学回归。

explore模式的cadence、duty、clearance分别相对原样本频率缩放、占空比平移和净空缩放，默认保持原规则；legacy模式消费原初值。其余 robot 字段由 leg、力臂、KF杆臂和配置验证使用。inertia 明确保留作模型资料，本 VMC 不使用惯量前馈，不是有效调参项。mass 为重力需求与归一载荷，不表示改 mass 必须自动同比例改腿首矩。q范围是数学/模型配置，物理 Profile 独立。peak 为配置检查峰值栏，不是可持续力矩。tau_limit、mu、各噪声、时效、速度与高度范围维持原消费。最大步长、DLS预算及原探索常量为固定算法常数，没有伪装为可调参数。

dw_diag 扩展同拍身份、阶段掩码、足B/W估计、KF校正腿数/创新/对角协方差/重获标志、IK位置/速度状态及残差、恢复/重试、分配能力与超时、原探索候选及风险。APP镜像保留这份值拷贝，同时复制当次输入的请求/提交/反馈数组及各源最早采样时刻和有效位。新增5Hz estimate_diag、wrench_diag、foot_actual、torque_snapshot，原10Hz control/feet/allocation亦带tick/epoch。序列化仍由成熟O01生成器完成，version仍指线协议V1，字段变化由新schema fingerprint区别，必须配同次构建schema。

cycles有效位仅表明该段完成，未运行段为零且mask清除；peak_cycles为累计最大分段周期，runs为尝试调用数，Motor原有工作周期/超期计数保留。原底层样本不伪造同步，跨拍对齐看sample_ms和tick，采样年龄看source_us/sample_valid。O01低频不能抓住每拍尖峰，新增镜像和带宽开销见资源报告，硬件上须实测。
