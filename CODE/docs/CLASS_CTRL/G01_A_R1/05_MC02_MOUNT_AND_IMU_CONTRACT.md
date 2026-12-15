# MC02 安装与 IMU

只读定位 dog_test 位于 ../../dog_monster/dog_test。USER_FILE/App/app_imu.c:18–24 明确 USB 侧朝狗头 +X、CAN1/CAN2 侧朝狗左 +Y、带 STM32 面朝天 +Z，IMU_MOUNT 是单位矩阵。Bsp/bsp_imu.c:144–157 对三轴原始有符号采样顺序直接缩放，加计为 m/s²、陀螺为 rad/s。tests/control/imu.c 使用真实 APP/滤波器与SPI替身，以正 roll 的 acc_y=+g sin(roll)、acc_z=+g cos(roll) 验证。这些资料属于软件/既有项目记录，没有本轮板级物理复验。

class_ctrl 的 BSP bmi088 亦按 xyz 解码及 SI 缩放，Attitude mount_axes={1,2,3} 同时用于加计和陀螺，只有这一层安装转换。Control 只减去 ESKF gyro bias，不重复旋转。ESKF 的 wxyz 为 B→W。平放静止比力 +Z，重力为 −Z；R_WB×specific_force_B−g 消除静止重力支撑比力。正 roll 左侧抬高，正 pitch 狗头降低，正 yaw 向左转。VMC 本轮转正到 W，与该语义一致。

新增 g3_attitude_app 的六个正负轴映射断言，保留原生产 ESKF 正负三轴及已知姿态重力测试。驱动与 ESKF 未改。mount_verified=false 保持。robot.imu_B 为 base_link 原点到 IMU 的 B 系位置，单位 m；当前零为未标定，后续须实测。杆臂项为 alpha×r + omega×(omega×r)，从IMU比力中扣除后旋到W。

B 端应输入机身系比力与去偏角速、B→W四元数，使用同一 xyz、SI、采样时间有效性契约；不要把 −g 当作平放加计，也不要再施加同一安装旋转。板级轴向和实物安装仍 PENDING，不授予动力许可。
