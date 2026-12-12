# G4.1 Dot 复验索引

工作区停在 R HEAD `6f3ea85725c07ab895156c382e307a21ca980955`，待 Dot 定向独立复验。

- [整改报告](G4_1_FIX_REPORT.md) · [关闭矩阵](G4_1_CLOSURE_MATRIX.csv) · [离线测试](G4_1_TEST_REPORT.md)
- [正式运行手册](../G4/G4_RUN_MANUAL.md) · [集中实机矩阵](../G4/G4_HARDWARE_PENDING_MATRIX.md)

`build/G4_1_EVIDENCE.zip` 包含 G4 原始指纹、最终源码指纹、逐文件补丁、定向前后夹具、回归、反汇编、五档 ELF/MAP/HEX/bin、O01 schema 和 SHA256SUMS。前置审计归档为 `../dog_wj-archives/dog_wj_G4_FINAL_20261210`。逐文件补丁以其审核通过文件身份的 G4 工作区为起点。

## 工程内复跑

```sh
python3 -B tools/tests/test_g4.py --evidence build/G4_1-evidence
DOG_WJ_TEST_ARM_PREFIX=G4_1 python3 -B tools/tests/test_g1.py
python3 -B tools/tests/test_g2.py
python3 -B tools/tests/test_g3.py
python3 -B tools/tests/g3_1_o01_time.py
```

从 ZIP 的 `evidence` 还原脚本至 `build/G4_1-evidence` 后，可运行 `build-matrix.sh`、`replay-dot.py`、`cubemx-verify.sh` 和 `elf-and-cube.py`。历史复验脚本使用原工程 `build/R_1-evidence/dot-fixtures`。CubeMX 脚本使用本机 6.14.0、STM32H7 1.12.1 与隔离 Xvfb。

Dot 原两包失败的刺激见 `dot-before/network_oracle.c`。整改版只调整启动许可的内部断言和预期结果。8 ms 快照冻结见 `dot-motor-{before,after}`，十二轴自动校零和 DMA STOP 见 `dot-after/network-real-rs485.c`，该夹具移除了旧人工确认调用。目录中的 `reproduce.sh` 或 `network-real-rs485-build.sh` 可重跑。
