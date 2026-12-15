# 回归与构建报告

所有结果为开发方离线自测。完整独审包位于 dog_wj-archives/dog_wj_20261213_CLASS_CTRL_G01_A_R1_Independent_Audit，已读取摘要、缺陷、闭合表、协调表和相关完整报告/证据。启动快照与独审冻结受检源码相符。原始证据不覆盖，R2结果独立保存。

## 结果

| 检查 | 结果及证据 |
| --- | --- |
| 三项原始失败复现 | before-gait.csv、before-identity.log，保留原夹具 |
| 修复后原夹具与正确断言版 | original-audit_gait.log、audit_gait_corrected.log、original-diagnostic_identity.log、diagnostic_identity_corrected.log |
| C11核心及UBSan | 五组CTest全通过，r2-ctest.log；含10种风险/恢复序列、多轮GATHER和OFF身份 |
| 原28步离线流程 | 28个命令阶段全通过（包含配置和构建，不等于28种算法场景），offline.json、offline-logs；所有四档从新建目录构建 |
| 独立C11/C++消费者 | 2/2通过，independent-api.log |
| 原14项相关回归 | 原r1/r1_est及独立定向夹具通过，r1-directed；含无承重未到位起立反例、加载交接、VMC、IK、KF、QP和参数 |
| 默认方案A生产路径 | 4000拍explore参考及原固定向量通过，explore-reference.json、reference.json |
| 闭链与边界 | 1177组数学测试、1098组控制域IK，branch.json及model.json |
| Motor/STOP/异步总线 | G1、G2、G3全通过，含断线不重校零、请求撤销及STOP epoch |
| O01 | 原生成/schema/解码回归通过，新增61个真实编码帧正常/急停/OFF通过，o01-identities.json |
| ESKF及时间 | 原eskf、g3_1_o01_time通过；未改ESKF |
| 冻结B近站姿受载5秒 | 3.006s首次SUPPORT，末高度.357349913m，FAULT=0 |
| 冻结B近站姿20秒 | 3.006s首次SUPPORT，8497个SUPPORT拍，末高度.354253484m，FAULT=0 |

模拟采用独审冻结B源码、原配置与脚本，复制至CODE/build独立构建，没有修改实际mujoco_sim。实际进程加载的libmujoco.so.4.0.0已由/proc/PID/maps确认并计算SHA256，见simulation/summary.json。此举避免将配置路径等同实际加载版本。原始tick/IMU CSV的无损gzip、脚本、参数快照和消费者指纹随证据交付。近站姿曲线保持独审基线，不能推论低位折叠起立、连续TROT或真实硬件已通过。

## ARM及资源

编译器 arm-none-eabi-gcc 13.2.1；四档新目录r2-final-*，包含Debug/Release和各自联合自测。资源来自ELF/Map，详见offline.json，单位B。

| 档位 | Flash | 相比独审R1 | AXI data/bss | DTCM静态 | DMA | RTT |
| --- | --- | --- | --- | --- | --- | --- |
| Debug | 199664 | +264 | 456/22984 | 23520 | 320 | 8320 |
| Release | 104008 | +184 | 456/22984 | 23520 | 320 | 8320 |
| Debug联合自测 | 204240 | +264 | 464/23144 | 24672 | 352 | 8352 |
| Release联合自测 | 107320 | +184 | 464/23144 | 24672 | 352 | 8352 |

上下文6464B、诊断1040B、控制线程栈配置16KiB，未增加持久状态和KF/QP/IK工作区。新增操作为固定大小feedback清零、固定次分支与OFF重置后3项赋值，无新增循环/迭代预算。Release最大单函数静态栈帧contact_qp3384B，scheme_speed2472B；这些不是整条调用链峰值，也不是MCU栈水位实测。保留既有RT-Thread编译器警告，未修改成熟内核。500Hz仍为目标，未测MCU周期、总线时序或硬件栈水位。

## 复现

从CODE运行；依赖使用现有系统工具和现有虚拟环境，无安装。

```bash
bash tools/tests/r2_directed.sh
DW_BUILD_PREFIX=r2-recheck DW_EVIDENCE=docs/CLASS_CTRL/G01_A_R2/evidence /home/monster/Projects/rl-workspace/.venv/bin/python -B tools/tests/class_ctrl.py
cmake -S docs/CLASS_CTRL/G01_A_R1/evidence/dot/api -B build/r2-independent-api -G Ninja -DCOMPONENT="$PWD/USER/Component"
cmake --build build/r2-independent-api
ctest --test-dir build/r2-independent-api --output-on-failure
python3 -B tools/tests/r2_o01.py
python3 -B tools/tests/r2_sim_regression.py --audit /home/monster/Projects/ELECT/my_project/dog_wj-archives/dog_wj_20261213_CLASS_CTRL_G01_A_R1_Independent_Audit --out build/r2-simulation-recheck
```

独立API配置以independent-api.log中的实际命令和CMakeLists为准；复验应使用新构建目录。重跑证据输出会更新R2结果，请先另存验收版本。最终源码指纹、与冻结版本的差异补丁、参数冻结证明及构建日志均在evidence。独审程序原本期望旧失败时，必须查看正确断言版和原始输出，不以退出码替代行为判断。
