# G01-A-R1 开发方整改交付

基线仍为 class_ctrl / 72b957ca002649a0652e89310c5fe647d8c880f4。开始时对 Dot 321 文件逐项 SHA256 核对，差异为零，见 evidence/baseline.json。完整验收包已定位于 dog_wj-archives/dog_wj_20261212_CLASS_CTRL_G01_A_Independent_Audit。原十二项缺陷及新增 PORT-01、IMU-01 逐项记录在 01_CLOSURE_MATRIX.csv。FIXED 是开发自测结论，等待 Dot 独立复验。

修正航向下的力矩轴、状态反馈起立交接、接触约束重获、闭链分支、DLS 完成检查和跨时钟锚定。Control 采用自身 Ops、固定读接口及 app_init 集中装配。补入选定 explore 路径的原始函数和同拍诊断。KF、QP、FK/J、ESKF、Motor 与 RTOS 架构保留。

本轮未使用探头、烧录、使能电机、改硬件核准、暂存或提交。mujoco_sim 与 dog_test 只读。硬件安装、持续力矩、500 Hz、实际滑移、低位起立和转向能力仍需联合仿真及实机验证。默认 Profile 与 mount_verified 保持原状态。

复现入口及资源在 07_REGRESSION_AND_BUILD_REPORT.md。源码接口保留函数签名和 dw_control_core target，新增参数、诊断和上下文布局需要双方重新编译，见 08_API_COMPATIBILITY.md。

G01-B补充任务见10–12报告。受载交接反例已在当前只读B入口获得稳定站立的软件证据。四份冻结IMU序列重放完成，但非重力比力的物理/数值来源仍PENDING；原地TROT已起摆后出现RR roll真实越界，持续动态运动仍PARTIAL，未放松边界。不可将这些待联合结论解读为全运动验收通过。

最终验证为28个离线命令阶段、四组Host CTest、原独立C/C++两组API测试、四档ARM构建与ELF检查。Release Flash 103824 B，Host context 6464 B、diag 1040 B；16KB控制栈保持。源码冻结清单为evidence/SOURCE_SHA256SUMS。G01-B补充后的最新构建日志在evidence/final-build-logs，之前日志仅作过程记录。
