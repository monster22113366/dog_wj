# G3.2 与阶段 R 联合 Dot 复验索引

阶段 R 的对照基线是 `94abbf61fb9598ab726de47a0a5cbf439fb5e849`。基线已经提交，阶段 R 仍留在工作区。

| 交付物 | 定位 |
|---|---|
| G3.2 定向报告 | [G3_2_REPORT.md](../G3_2/G3_2_REPORT.md) |
| G3.2 证据 | [G3_2_EVIDENCE.zip](../../build/G3_2_EVIDENCE.zip)，含 Dot 起点指纹、两个 Python 文件差异、G2 至 G3.2 全差异、冻结 ID、实际五档冻结构建及定向回归 |
| 阶段 R 架构 | [重构报告](ARCHITECTURE_REFACTOR_REPORT.md) · [架构标准](ARCHITECTURE_STANDARD.md) · [对照矩阵](ARCHITECTURE_CLOSURE_MATRIX.csv) · [接口及装配](MODULE_INTERFACE_REFERENCE.md) |
| 运行及安全 | [所有权](DATA_AND_RESOURCE_OWNERSHIP.md) · [线程初始化](THREAD_AND_INITIALIZATION.md) · [安全专项](GATE_R_SAFETY_REPORT.md) · [测试](GATE_R_TEST_REPORT.md) |
| 阶段 R 证据 | [REFACTOR_EVIDENCE.zip](../../build/REFACTOR_EVIDENCE.zip)，含增量补丁、前后指纹、Dot 夹具配对、五档 ELF/MAP/反汇编、CubeMX、O01、ESKF |
| 下一阶段与实机 | [G4 准备度](G4_READINESS_UPDATED.md) · [硬件矩阵](HARDWARE_PENDING_MATRIX.md) |

在冻结提交的隔离副本上，用阶段 R 归档中的 `source.before.sha256` 检查文件并应用 `phase-r.patch`，然后核对 `source.after.sha256`。补丁已在隔离副本按此方式重放。

```sh
sha256sum -c "$E/source.before.sha256"
git -c core.whitespace=cr-at-eol apply --check "$E/phase-r.patch"
git -c core.whitespace=cr-at-eol apply "$E/phase-r.patch"
sha256sum -c "$E/source.after.sha256"
```

五档配置及命令沿用 [G3 构建索引](../G3/README.md)。另执行 `python3 -B tools/tests/g3_1_o01_time.py`，可附加 `--dot-capture` 和 `--dot-missing-marker`。两个参数分别指向 Dot G3.1 审计中的原始与缺标记捕获。按 `R-evidence/compare_at_boundaries.py` 提供三个参数可重放配对夹具，依次为输出目录、G3.2 源码副本和 Dot 的 `evidence/independent` 目录。脚本从阶段 R 项目根目录运行。

CubeMX 使用 `regen.mx` 的三条工程命令，调整为当前隔离副本路径。启动离屏 CubeMX 后匹配本地 FW_H7 V1.12.1，恢复既有供电补丁并复建两档。日志中的 `project path` 返回 KO，已加载的实际隔离工程按原路径成功生成，原始生成输出及工作区对应比对均留档。
