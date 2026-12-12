# v2dgg_description

从用户提供的 `v2dgg.step` 派生的机器人描述。原始 STEP 不修改。装配共解析 649 个节点和 619 个几何零件；保留 616 个零件，排除 3 个名为“运动演示拖拉点”的 CAD 拖动辅助实体。外观网格按刚性部件重新分组并简化，仿真碰撞使用独立代理几何。材料颜色用于区分部件，不代表 STEP 原始材质。

## 交付

| 文件 | 用途 |
|---|---|
| `urdf/v2dgg.urdf` | 26 连杆、25 个树形关节，其中 12 驱动、8 被动、5 固定；标准 package URI 资源引用 |
| `meshes/visual/` | 配套 STL 外观网格，单位米 |
| `meshes/collision/` | 从 CAD 足垫生成的凸碰撞网格 |
| `mjcf/v2dgg_fixed.xml` | 固定基座、显式闭环约束和 12 个关节输出端力矩执行器 |
| `mjcf/v2dgg_floating.xml` | 浮动基座版本，平地 RL 环境使用此闭环模型 |
| `config/model_parameters.json` | 转轴、来源、估算惯性、动作顺序、临时限位及缺项 |
| `config/part_assignments.json` | 每个 CAD 零件归属的刚体及估算质量 |
| `config/loop_closures.json` | 四个连杆闭环的连接点和被动关节映射 |
| `config/reference_poses.json` | CAD 零位与站立参考姿态；由检查脚本产生 |

## 真实运动拓扑

四条腿均由 CAD 孔轴识别为平行四连杆机构。每腿有 roll、hip、knee_motor 三个驱动坐标以及 knee_passive、rod_passive 两个被动坐标。几何测得四条腿的 AB 大腿长度和 DE 拉杆长度均约 230 mm，AD 与 BE 连接向量一致。此解释来自 CAD 几何，尚需实机结构核对。

```text
base -> carrier (roll)
          |-> thigh (hip) -> shank (knee_passive) -> foot (fixed)
          |-> rocker (knee_motor) -> rod (rod_passive)
                                      E <---闭环---> shank 的 E
```

URDF 是在 E 点断开的树形描述，URDF 文件本身不会自动施加闭环。MJCF 使用四个 equality/connect 闭合各腿的 E 点。后续在其他物理引擎使用 URDF，也必须添加对应闭环约束；不能将 20 个转动关节当作 20 个独立动作训练。

CAD 姿态为关节零位，按模型统一 y 正向轴约定：

```text
knee_passive = knee_motor - hip
rod_passive  = hip - knee_motor
```

`scripts/robot_runtime.py` 的 `expand_motor_positions()` 可由 12 个电机输出端角度得到完整的 20 个关节状态，用于运动学/RViz。动力学仿真通过实际闭环约束求解被动关节，不应在每个物理步强行重写被动角度。

## 电机和坐标

用户已确认：IM6014 输出轴直接连接机构，保留电机内置减速，无额外外部减速。官方产品页标注内部传动 3:38，因此电机转子与输出端的转速比为 38/3。URDF SimpleTransmission 记录该内部比值；MJCF 关节和执行器全部使用输出端角度/力矩，`gear=1`，不可再次乘减速比。

[宇树 IM6014 参数页](https://www.unitree.com/mobile/IM6014/)给出的单电机质量为 535 g，同向峰值力矩 31.7 Nm、60 V 空载转速 54.2 rad/s。本模型将这些上界写入关节元数据，不把峰值作为可持续力矩。用户指定 6S 电池，当前按 LiPo 的 22.2 V 标称、25.2 V 满电估计。已通过平地验收的 RL 配置使用输出端 20 Nm 限幅、20.054 rad/s 空载速度与近似线性包络，Kp=[120,240,240]、Kd=[4,4,4]。这些是仿真选择，持续力矩、转动惯量和响应未实测。CAD 中 12 台电机的质量按 535 g 估算，其余安装卡箍另计。

坐标为 x 向前、y 向左、z 向上；基座原点相对 STEP 原点平移了 `[0, 0, -8.56] mm`。CAD 装配零位不是编码器零位，当前正负方向也不是已标定的电机通信方向。

## 质量、碰撞与训练边界

当前约 **12.934 kg 是估算质量，不是称重结果**。STEP 中没有可确认的材料密度、部件实测质量或惯性。结构件根据名称暂用铝 2700、玻纤 1850、打印件有效密度 900、钢 7850、铜套 8500、橡胶 1100 kg/m³；电机和 MID360 分别用官方标称质量归一化。未对 CAD 中缺失的电芯、计算机、相机和线束另加猜测载荷。所有连杆惯性都由这些估算质量和 CAD 体积积分得到。

轴承/孔轴和杆长从 CAD 读取；关节角度范围、阻尼等是导入/预览用的临时参数，不是机械硬限位。站立参考姿态为 roll=0、hip=-1.0、knee_motor=0.6 rad，不表示已经训练或实机站立通过。

足垫碰撞取 CAD 凸包，机身和其他部件使用初版箱体/圆柱代理。真实连杆存在槽内运动，当前 MJCF 排除了同腿 carrier/thigh/shank/rocker/rod 之间的内部碰撞，避免初版代理错误封堵槽口。同腿自碰撞和完整机械可行范围尚未验证；用户已授权在此近似下进行仿真验证。

`mid360_link` 保留 STEP 中雷达装配几何和位置。该刚体的坐标轴用于 CAD 网格表达，不冒充经过标定的雷达光学坐标轴。CAD 雷达导入变换另存于传感器配置。相机安装外参暂缺，未放入虚构的相机实物。

用户已授权沿用估算质量、自定义关节和驱动参数，模型状态为 `ready_for_simulation_training=true`、`ready_for_hardware_deployment=false`。已训练策略及固定配置见根目录 `output/walk_release/`，可用 `launch_walk.ps1` 运行。60 秒原生 MuJoCo 回放实际前进 17.79 m，四腿各完成 72 次有效摆动，无跌倒和非足端触地；这只证明当前估算模型的平地能力。实机部署前仍需实测质量/载荷、持续力矩与速度包络、编码器零位/方向、硬限位及驱动时序。

## 使用与验证

在工程根目录执行：

```powershell
.\launch_robot.ps1                 # 查看运动学站立参考姿态
.\launch_robot.ps1 -CadPose        # 查看原 STEP 折叠姿态
.\launch_robot.ps1 -Arena          # 在障碍赛地图中查看机器人
.\.venv\Scripts\python.exe scripts\validate_robot.py
```

查看器固定显示参考姿态，不运行行走控制器。`output/robot_validation/joint_kinematics_check.gif` 是预设关节扫动的运动学证据，不是学习到的步态。检查脚本验证 URDF 资源、树结构、惯性正定性、URDF/MJCF 前向运动学一致、100 组随机姿态闭合、约束秩对应 12 个独立关节自由度，以及固定基座 1 秒重力约束数值检查。没有把这些检查解释为站立、行走或越障成功。

依赖先安装根目录 `requirements.lock.txt`；仅重新解析 STEP/重建网格时再安装 `requirements-cad.txt`。重建需要原始 STEP：

```powershell
.\.venv\Scripts\python.exe scripts\inspect_step.py C:\path\to\v2dgg.step
.\.venv\Scripts\python.exe scripts\build_robot.py
.\.venv\Scripts\python.exe scripts\validate_robot.py
```

ROS 2 可将此目录作为 `v2dgg_description` 包安装后由 robot_state_publisher 使用。这里没有提供实机 ros2_control 驱动；URDF transmission 标签不是电机通信实现。
