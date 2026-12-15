# 自动零位校准与仿真初始化契约

## 启动前提和软件行为

真实整机上电前由操作者保证整体趴下、四腿处于规定机械折叠姿态。软件无法仅由静止STOP反馈证明这一物理姿态。本轮只读复核 app_motor.c 的 feedback_check、calibrate、motor_policy_step，没有重写自动校准或修改硬件Profile。

已核准、映射完整的整机 Profile（bench_only=false）首次启动自动进入校准窗口，不要求额外fold按钮。feedback_check先检查全部活动轴接收完整性、位置连续性、新鲜度及硬边界；calibrate再要求全部轴STOP、速度低、折叠位移稳定并持续 stable_ms。条件中断重新累计稳定时间，超时回STOP等待，不强行写零。首次成功保存12个编码器角为zero，calibration_count=1，反馈模型角写为各轴fold_q，返回STOP/READY并保持失能。后续由独立许可、遥控器STAND及控制核心起立参考触发动力。

掉线导致参考丢失后，保留zero和calibration_count，阻止重新自动校零，维持失能/需重新准入。掉线恢复不是启动校准事件。新增G2回归在丢失反馈后重放新鲜稳定STOP、反复fold请求，验证zero字节不变、count仍1、calibrated仍false且输出失能。首次完整稳定校准及不充分反馈拒绝已有G2回归全部保留。

默认硬件仍为FR_ROLL单轴台架Profile（bench_only=true，单轴请求打开窗口），另11轴未映射、未核准。上述整机自动流程必须以真实12轴硬件Profile核准为前提，不能据此声称默认固件已经允许整机上电运动。

## 编码器与模型

对第i轴，theta为IM6014转子连续角，theta0为折叠姿态读数，ratio为正传动比，sign为方向±1：

```
q_model = sign * (theta - theta0) / ratio + fold_q
omega_model = sign * omega_rotor / ratio
tau_feedback_model = sign * ratio * tau_rotor
```

角度rad、速度rad/s、力矩N·m，模型轴序FR/RR/RL/FL、roll/hip/knee_motor。保存编码器基准不是把所有模型角强制设零，也不是向驱动器发送编码器清零命令。fold_q来自独立核准Profile的模型折叠角。公共机械默认fold=(0,0,0)是当前CAD模型坐标约定；若未来核准Profile不同，必须显式保持模型坐标一致，不能重校零掩盖偏置。

B端模拟折叠启动时先设置实际模型主动角 q_init=q_fold，闭链被动角按(k−h,h−k)及合法装配分支构造。若模拟编码器，使用 theta_init=theta0+sign*ratio*(q_init−fold_q)，然后按同一公式还原。机身位置和碰撞几何需与当前MJCF相容，不能由“编码器相对零”推出世界高度或全部关节角为零。

本轮近站姿支撑回归从模型 q=(0,−1,.6) 附近开始，是已校准模型坐标的算法实验，不是允许真实整机在站姿重校零的证据。仿真不实现Motor时仍必须保持公共核心DISABLED初始化、重新授权及epoch约束。

真实轴向、ID、零偏、折叠机械重复性、输出传动比和十二轴完整启动仍待实机核准；本轮无硬件操作。机械质量、惯量、pad及关节控制域冻结。
