# dog_wj G3 交付索引

G2 开发基线为 `18b93c295c0b35def50f2c4b068405fe5de7e2da`。G3 改动留在 `main` 工作区供 Dot 复验。

| 资料 | 内容 |
|---|---|
| [开发报告](development.md) | 六项整改矩阵、架构、接口、安全、O01、离线验收 |
| [板级与训练参数](interfaces.md) | BMI088、SBUS、电气与 DMA 依据、遥控映射、训练配置调查 |
| [Adaptive ESKF](eskf.md) | 坐标、误差模型、滤波参数、独立试验与局限 |
| [集中实机验收](hardware.md) | G1/G2 前置条件、实机步骤、故障定位、放行条件 |
| [Dot 复验归档](../../build/dog_wj-G3-review.zip) | 工作区补丁、源指纹、文件清单、四类测试日志、五档 ELF/MAP/反汇编、重生成证据、CSV 和曲线 |

从仓库根目录构建及复验。交叉编译使用 STM32H723 的既有 ARM 工具链。ESKF 图表环境需要 NumPy 与 Matplotlib，其余脚本仅用 Python 标准库和主机 C 编译器。

```sh
cmake --preset Debug -B build/G3-Debug
cmake --build build/G3-Debug
cmake --preset Release -B build/G3-Release
cmake --build build/G3-Release
cmake --preset Debug -B build/G3-OnlySelfTest -DG3_SELF_TEST=ON
cmake --build build/G3-OnlySelfTest
cmake --preset Debug -B build/G3-SelfTest \
  -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON -DG2_SELF_TEST=ON -DG3_SELF_TEST=ON
cmake --build build/G3-SelfTest
cmake --preset Release -B build/G3-SelfTest-Release \
  -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON -DG2_SELF_TEST=ON -DG3_SELF_TEST=ON
cmake --build build/G3-SelfTest-Release

python3 -B tools/tests/test_g1.py
python3 -B tools/tests/test_g2.py
python3 -B tools/tests/test_g3.py
python3 -B tools/tests/verify_g1_elf.py build/G3-Debug build/G3-Release \
  build/G3-SelfTest build/G3-SelfTest-Release build/G3-OnlySelfTest
python3 -B tools/tests/test_eskf.py --out build/G3-evidence
```

重生成使用 CubeMX 6.14.0 和 FW_H7 V1.12.1，在临时副本打开当前 `dog_wj.ioc`、Generate Code，再于副本根目录应用 `git -c core.whitespace=cr-at-eol apply USER/BSP/system/cubemx-power.patch`。保留用户代码区，重新配置 Debug 和 Release，检查生成 C/H、Flash 装载镜像、O01 schema 及 ELF。

Dot 可以用 `evidence/source.patch` 在基线临时副本重建本次源码。归档中的 `source.sha256` 可用 `sha256sum -c` 核对。出现路径变化时重新配置 CMake。验收证据中的地址仅适用于该目录的 ELF。
