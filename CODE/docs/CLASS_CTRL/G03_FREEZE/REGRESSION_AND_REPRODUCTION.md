# 离线复现

用干净的冻结 Git 导出副本运行，所有构建和原始日志均保存到仓库外；不要在生产工作树跑会写证据的历史脚本。

- MCU：进入副本 CODE，设置 DW_REFERENCE_PARENT 为包含既定 MATLAB_SIM 参考工程的目录，DW_BUILD_PREFIX=r2-g03，DW_EVIDENCE 为已创建的外部输出目录，运行 python -B tools/tests/class_ctrl.py（28 组，包含四档 ARM）。O01 在隔离副本用 tools/tests/unified_o01.py，准备需要的 O01 夹具与输出目录，验证正常、ESTOP、OFF。
- MuJoCo：从副本 mujoco_sim 执行 python tools/build_identity.py OFF ON（Headless）或 ON ON（Viewer）/ OFF OFF（fixture-only），再对返回目录用 ctest --test-dir <实际目录> --output-on-failure。运行本项目的 g03_regression/run.py 时使用绑定好的 dw_sim 和独立输出目录。采用已冻结运行库和物理模型。
- 实机和手动 Viewer 非本回归范畴。历史 replay 非普通入口；如研究 ESKF 回放，取 G02_UNIFIED_CONTROL 的已验证 knee/U03 清单下 CODE/USER/Component/eskf/eskf.c 与 eskf.h，以及既有 G02 Batch01 独立归档的 est/input 原始输入。在外部隔离目录复用历史回放说明，不覆盖候选或 Git 文件。
- Git 保留少量原模型 CAD（包括历史归档资产）及被现有回归直接读取的小型数据夹具，例如 G01_B_R2 的真实故障窗测试数据。未跟踪历史大型归档仍留在原位置，不纳入冻结提交。
