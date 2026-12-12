# dog_wj G2 交付索引

G1 开发基线为 `b7b78d58d7b7c539581454b4d39babcb4f54148a`。G2 源码与文档留在 `main` 工作区，供 Dot 审核。

| 阅读项 | 内容 |
|---|---|
| [开发报告](development.md) | 初始化、线程、模块接口、控制安全、G1 整改及验收结果 |
| [协议与板级依据](wire.md) | 官方出处、CRC 黄金向量、串口与接线、周期预算、关节配置来源 |
| [人工实机验收](hardware.md) | 逐步扩大测试范围、Ozone/O01、诊断与恢复、待确认项 |
| [源码及证据归档](../../build/dog_wj-G2-review.zip) | G1 基线后的补丁、源指纹、文件清单、构建与交叉验证日志、ELF/MAP/反汇编和 schema |

仓库根目录执行以下离线复验。对 `Release` 同样构建。S01/G1/G2 联合自测在不同目录配置三项 `*_SELF_TEST=ON`。

```sh
cmake --preset Debug -B build/G2-Debug
cmake --build build/G2-Debug
cmake --preset Release -B build/G2-Release
cmake --build build/G2-Release
cmake --preset Debug -B build/G2-SelfTest \
  -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON -DG2_SELF_TEST=ON
cmake --build build/G2-SelfTest
cmake --preset Release -B build/G2-SelfTest-Release \
  -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON -DG2_SELF_TEST=ON
cmake --build build/G2-SelfTest-Release
python3 -B tools/tests/test_g1.py
python3 -B tools/tests/test_g2.py
python3 -B tools/tests/verify_g1_elf.py build/G2-Debug build/G2-Release \
  build/G2-SelfTest build/G2-SelfTest-Release
```
