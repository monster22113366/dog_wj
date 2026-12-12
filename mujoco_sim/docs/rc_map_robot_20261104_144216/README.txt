地图 MJCF 与机械狗 URDF 资源包

1. 地图入口：scenes/arena.xml
   当前修正版 reference_clockwise_20261103，14 x 6 米，包含全部8类障碍。
   上下坡方向、砖木坑方向、轮胎和楼梯中心线均沿用当前工程。
   scenes/obstacle_01.xml 到 obstacle_08.xml 是各障碍的独立地图。
   assets/markers/ 是地图引用的二维码图片；config/arena.json 记录布局。
   以上地图 MJCF 可以在 MuJoCo 中单独加载，不包含机械狗。

2. 机械狗 URDF：robots/v2dgg_description/urdf/v2dgg.urdf
   这是原始 ROS package:// 引用版本，模型与网格原样复制。
   完整 ROS 描述包位于 robots/v2dgg_description/，包含 package.xml 和 CMakeLists.txt。
   不使用 ROS 资源查找时，可以使用同目录的 v2dgg_relative.urdf。
   relative 版本只将网格地址改为相对路径，并设置 MuJoCo strippath=false。
   两个 URDF 的几何、质量、惯性、关节和传动定义相同；单位为米、千克、弧度。

3. 四连杆机构
   URDF 是在闭环连接点断开的树形模型：12个驱动、8个被动、5个固定关节。
   URDF 本身不施加四条腿的闭环约束。
   约束信息：robots/v2dgg_description/config/loop_closures.json。
   MuJoCo 闭环动力学模型：robots/v2dgg_description/mjcf/v2dgg_floating.xml。
   固定基座模型：同目录 v2dgg_fixed.xml。
   这些 MJCF 含4个 equality/connect 约束和12个执行器，附带平地。
   估算惯性、关节限位和电机元数据的含义见模型目录 README.md。

4. 使用时保留文件夹结构
   资源引用均能在本文件夹内解析，移到其他盘或其他电脑时请复制整个文件夹。
   ROS 可加载原始描述包；支持相对网格路径的软件可直接加载 relative URDF。
   安装 MuJoCo 后，Python 加载示例：
     import mujoco
     model = mujoco.MjModel.from_xml_path("scenes/arena.xml")
   将路径换成上述机器人 MJCF 或 relative URDF 即可分别加载它们。

5. 已执行的检查
   全部 XML/URDF 外部资源引用均存在且位于本包内。
   URDF 26个连杆、25个关节构成单根连通树。
   全场地图、8个独立障碍、2个机械狗 MJCF 和相对路径 URDF 已用原生 MuJoCo 编译。
   validation.json 保存实际检查结果；SHA256SUMS 保存交付文件校验值。
   此检查验证模型资源完整和可加载，不是动作、比赛或硬件验收。
