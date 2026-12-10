# R.1 Dot 定向复验索引

[整改报告](R_1_FIX_REPORT.md) · [架构关闭矩阵](R_1_ARCHITECTURE_CLOSURE_MATRIX.csv) · [测试报告](R_1_TEST_REPORT.md) · [完整证据包](../../build/R_1_EVIDENCE.zip)

| 证据 | 用途 |
|---|---|
| `identity.log`、`source.before.sha256` | 核对 Dot 261 项审核输入、HEAD 和暂存区 |
| `r_1.patch`、`source.after.sha256`、`patch-replay.log` | 应用到未提交阶段 R 树的增量、重放和最终完整指纹 |
| `dot-fixtures/`、`dot-paired.log`、`o01-wire-decode.log`、`o01_matrix.log` | 原 Dot 夹具前后对照及类型/注册适配，生产原始帧、主机解码和时基统计 |
| `arm/`、`verify-elf.log`、`regen/` | 五档实际镜像、关键反汇编、两档 CubeMX 重生成和逐字节对照 |
| `scope-protection.log`、`test_g*.log`、`ubsan.log` | 算法、安全配置、线程表等受保护文件核对与三套回归 |

复验时从匹配 `source.before.sha256` 的阶段 R 隔离副本开始。运行 `git -c core.whitespace=cr-at-eol apply --check "$E/r_1.patch"`，应用后使用 `sha256sum -c "$E/source.after.sha256"`。此处 `E` 指向解包目录的 `R_1-evidence/`。阶段 R.1 未提交，正式 HEAD 仍为 G3.2。

按 [G3 构建索引](../G3/README.md) 重建五档，运行 G1～G3 测试、`g3_1_o01_time.py` 和 `verify_g1_elf.py`。归档 `replay_dot.py` 从 R.1 根目录运行，依次传入输出目录、已核验阶段 R 副本及 Dot 203251 的 `evidence/`。它使用原 C 断言重放，R.1 仅在必要处调整注册或注入，并检查观察推进次数。CubeMX 生成命令及补丁结果见 `regen/`。

生产入口集中在 `USER/APP/app_init.c`；R-A01 可从五个模块的 `*_register`、自身 Ops 与公共入口追踪，R-A02 可从 `app_observer_register` 和 `telemetry_register` 追踪。待 Dot 定向复核；实机及 G4 均未开展。
