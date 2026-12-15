# 公共契约 v1.0-R1-domain1 / diag1

轴序和坐标不变。数学域为各主动q_min/q_max且|k−h|≤2.8，dw_fk在该域计算真实消元FK/J；false时输出不可读取。控制域额外要求 alpha−π+branch_margin < k−h < alpha−branch_margin，alpha=atan2(.009576564051,−.02631139337)，默认margin=.05 rad。控制域连接fold=(0,0,0)与stand=(0,−1,.6)。这是CAD装配条件数与分支契约，实物核准范围仍由Profile决定。

正负样本（roll均0）

| hip,knee | 判定 |
| --- | --- |
| 0,0 | fold允许 |
| −1,.6 | stand允许 |
| 0,−.3491 | 数学允许、控制拒绝，负向退化邻域 |
| 0,−.5 | 数学允许、控制拒绝，另一装配侧 |
| −1.4,1.393 | 数学允许、控制拒绝，正向退化邻域 |
| −1.4,1.3 | 控制允许 |

边界是严格开区间，以float计算为准，测试应离边界保留数值余量。dw_ik只返回控制域候选，按seed距离选合法支。不可达返回false，可能返回同足点的另一合法近邻逆解，不承诺返回原关节角或离域seed。数学上可求值的足点不一定有可控制逆解。B测试应同时保留全部数学样本与控制拒绝负对照。连续执行须逐拍验证实测和参考域，起摆使用17点轨迹预检，不能仅验证一帧端点。预检不证明硬件避碰或MuJoCo被动支链在冲击下不偏离。

| 字段 | 单位与有效性 |
| --- | --- |
| tick/now_us/epoch | 算法调用身份；profile已完成阶段由valid_stages位1…6表示FK、contact、KF、L1、L2、L3。早退mask不含未执行段 |
| rise_error/rise_load_error/rise_speed | 最大原始角误差rad、载荷补偿PD误差rad、最大关节速率rad/s，RISE轨迹末端后刷新 |
| rise_height_error | 生效height_ref−估高，m；不代表已完成精确高度跟踪 |
| transfer | [0,1]互补支撑比例，真实承重资格后才推进，失信冻结；不是触地测量 |
| guard_distance/guard_arm | 捕获点距支撑线m、沿线力矩等效臂m；guard_reason的位0投影越界、1距离、2力矩臂、3垂力、4摩擦、5支撑线过短 |
| joint_ref/joint_speed_ref | 输出轴rad/rad/s，本拍L2生成的参考，L3摆动DLS后再次同步，valid_stages包含L3时为本拍最终关节解 |
| ik_status | 0未运行、1位置收敛、2残差超限、3分支不允许；非1不能作为可用位置解 |
| ik_residual/ik_velocity_residual | m / m/s，最终FK与目标差、速度DLS残差。速度状态1在velocity_noise内、2限速/正则后的近似，非位置成功标志 |
| innovation/covariance | 最后新足速度校正前创新m/s，p/v对角协方差m²/(m/s)²；observations为本拍足数，reacquiring为保守重获腿位 |
| foot_B/foot_W/goal/speed | 机身相对/世界估计/世界目标m、世界目标速度m/s；不来自真值 |
| support_ratio/support_outage | 已分配Fz/本拍请求Fz及严重欠支撑累计秒。QP数值状态与物理能力分开 |
| health/reason | NORMAL/DEGRADED/FAULT及公共位掩码，停机输出优先于历史stage |

诊断的身份与valid_stages必须合读。重复观测不会被记录成新的独立测量；O01 frame时间不是采样时间。必要最终关节参考已在actuate结束时同步到diag，B无需复制DLS或guard实现。
