# 回归与构建

开始时 HEAD 和 CODE 321 文件与 Dot 相同，基线哈希逐项一致，未覆盖验收后修改。原 Dot 夹具保存在 evidence/dot，原输出保留；复现旧缺陷的 before 日志单独命名。corrected 目录只调整旧缺陷的预期行为与必要APP新装配，不能把旧的正常退出当修复。原KF使用审核包的冻结源码重新编译，before-kf.log保留+.30m/s自锁。旧VMC、不可达IK、重试和时钟/参数反例均有before日志。

完整入口（不连接硬件）

```sh
DW_BUILD_PREFIX=r1b-final DW_EVIDENCE=docs/CLASS_CTRL/G01_A_R1/evidence \
 /home/monster/Projects/rl-workspace/.venv/bin/python -B tools/tests/class_ctrl.py
bash tools/tests/r1_directed.sh
```

共28个命令阶段，包含配置/编译，不能算作28个独立算法场景。严格C11+UBSan四组CTest，独立C++消费端，原15固定向量，1177组数学域对照与控制域候选检查，四腿被动约束秩扫描，G1十项/G2/G3/ESKF/O01和双总线STOP epoch。独立QP2000组包含1500收敛、500迭代上限可行，最大违反3.55e−14。explore原函数与移植函数4000拍逐项零误差；r1.c另含6000拍正反/零速输入及支撑退让。MODE改正夹具保留独立五次公式、无承重末端PD、提前趴下、模式反转与急停。

| 镜像 | Flash旧→新 B | AXI data+bss B | DTCM bss B | DMA / RTT B |
| --- | ---: | ---: | ---: | ---: |
| Debug | 161888 → 199400 | 23440 | 23520 | 320 / 8320 |
| Release | 82256 → 103824 | 23440 | 23520 | 320 / 8320 |
| SelfTest | 166472 → 203976 | 23608 | 24672 | 352 / 8352 |
| SelfTest-Release | 85568 → 107136 | 23608 | 24672 | 352 / 8352 |

每档源码/ELF/schema SHA256、节地址、最大栈帧记录于 evidence/offline.json。构建在新建的 build/r1b-final-{Debug,Release,SelfTest,SelfTest-Release}，.su 开启，正常16KB控制栈未变。控制上下文增加探索固定存储及诊断，sizeof见final-host.log。KF仍18×18、每足7个标量更新；QP仍32轮；DLS仍25轮。新增共识每拍最多16对三维比较，起摆路径每腿17点解析IK，探索每拍固定分支、每整周期统计，无无界循环。bridge的本地兼容状态按值拷贝，增加栈和复制成本，静态栈帧不是完整调用链最坏证明。

Release仍有原RT-Thread thread.c:797警告，rt_thread_control未链接；无新警告。O01组数和缓冲变化、实际schema指纹见生成schema和offline.json。增加低频诊断会占用带宽，需在板上复核。未使用Host计时冒充500Hz。CubeMX再生成、实际部署和硬件事项均见09。

证据中的同拍字段只保证算法读入快照及输出关联，异步传感器具有不同来源时间。控制算法在Motor前置安全故障时可能未运行，上一份诊断必须按其原身份读取。

G01-B补充后再次以全新r1b-final四目录执行28阶段，原独立C/C++ API夹具另行复验见evidence/independent-api.log。新增trace回放见12报告，受载实际接入见10。最终日志在evidence/final-build-logs。原档位的Flash等数据保留在父目录offline.json，本轮值以本目录evidence/offline.json为准。
