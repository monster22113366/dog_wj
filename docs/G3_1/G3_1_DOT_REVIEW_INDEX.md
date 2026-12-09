# G3.1 Dot 定向复验索引

基线是 Dot 已审核的 G3 工作区快照，HEAD 为 `18b93c295c0b35def50f2c4b068405fe5de7e2da`。请核对并在该未提交 G3 快照的隔离副本应用补丁。归档放在 [G3_1_EVIDENCE.zip](../../build/G3_1_EVIDENCE.zip)，目录 `G3_1-evidence/` 内含以下材料。

| 归档文件 | 用途 |
|---|---|
| `source.before.sha256`、`identity-before.log` | 对照 Dot 审核快照与 Git 起点 |
| `g3_1.patch`、`changed_files.txt`、`source.after.sha256`、`patch_replay.log` | G3.1 专属补丁、文件范围和隔离重放证明 |
| `test_g1.log`、`test_g2.log`、`test_g3.log`、`test_o01.log`、`ubsan.log` | 主机与定向回归 |
| `dot_probe_replay.py`、`dot_probe_replay.log`、`dot_probes/` | 使用原审计夹具重放和更新后的结果断言。执行者为 Codex |
| `dot_capture/`、`eskf/` | Dot 原始采集经新版工具重算的报告，以及 ESKF 合成数据和图表 |
| `arm/`、`verify_elf.log`、`toolchain-and-schema.log` | 五档构建日志、ELF、MAP、符号表、段、链接命令、关键反汇编、O01 schema 及 SHA-256 |

在 Dot 审核快照的隔离副本根目录执行。将 `E` 指向解包后的证据目录。

```sh
sha256sum -c "$E/source.before.sha256"
git -c core.whitespace=cr-at-eol apply --check "$E/g3_1.patch"
git -c core.whitespace=cr-at-eol apply "$E/g3_1.patch"
sha256sum -c "$E/source.after.sha256"
```

按 [G3 构建索引](../G3/README.md) 的五档配置构建，保留其目录名。另在工程根目录运行以下命令。

```sh
python3 -B tools/tests/test_g1.py
python3 -B tools/tests/test_g2.py
python3 -B tools/tests/test_g3.py
python3 -B tools/tests/g3_1_o01_time.py
python3 -B tools/tests/verify_g1_elf.py build/G3-Debug build/G3-Release \
  build/G3-OnlySelfTest build/G3-SelfTest build/G3-SelfTest-Release
python3 -B tools/tests/test_eskf.py --out build/G3_1-eskf
```

重算 Dot 原始采集时，`--dot-capture` 指向原审计 `evidence/independent/o01/capture`。可省略 `--out` 以在临时目录运行，或传入新的空目录保留输出。原归档只读使用。

复验源码入口为 [Motor DMA 守卫](../../USER/APP/motor/app_motor.c)、[Motion 到 Crouch 的策略转换](../../USER/APP/motor/motor_policy.c)、[BMI088 完成边界](../../USER/BSP/bmi088/bmi088.c) 与 [O01 连续时间段](../../tools/telemetry/analyze.py)。

G3.1 等待 Dot 独立复验及用户授权。G3 仍未提交。
