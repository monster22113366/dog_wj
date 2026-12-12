# dog_wj G1 独立审核资料索引

交付工作区基于 `main` / `63b124e`。APP 使用 RT-Thread 单级抢占和集中静态线程表。以下资料可供 Dot 审核、复验和定位证据。

| 审核事项 | 入口 |
| --- | --- |
| G1 源码、初始化及版本说明 | [开发报告](development.md) |
| 静态资源、注册和线程入口 | [线程表](../../USER/APP/scheduler/app_thread.def) · [资源与启动](../../USER/APP/scheduler/app_thread.c) · [APP 运行入口](../../USER/APP/system/app_runtime.c) |
| S01 基线与回归 | [开工状态](../../build/G1-evidence/s01-baseline/workspace.txt) · [S01 原始 ELF/MAP 验证](../../build/G1-evidence/s01-baseline/s01-offline-elf-map.log) · [S01 报告](../../USER/S01-development.md) |
| G1 构建产物 | [Debug MAP](../../build/G1-Debug/dog_wj.map) · [Release MAP](../../build/G1-Release/dog_wj.map) · [Debug 联合自测 MAP](../../build/G1-SelfTest/dog_wj.map) · [Release 联合自测 MAP](../../build/G1-SelfTest-Release/dog_wj.map) |
| G1 构建日志 | [Debug](../../build/G1-Debug/build.log) · [Release](../../build/G1-Release/build.log) · [Debug 自测](../../build/G1-SelfTest/build.log) · [Release 自测](../../build/G1-SelfTest-Release/build.log) |
| 第三方与工作区 | [供应商文件 SHA-256](../../build/G1-evidence/vendor-sha256.txt) · [最终变更清单](../../build/G1-evidence/changed-files.txt) |
| ELF 与功能测试 | [ELF、MAP、异常反汇编](../../build/G1-evidence/elf-map.log) · [主机功能测试](../../build/G1-evidence/offline-functional.log) · [模拟 OpenOCD 配置](../../build/G1-evidence/openocd-config-offline.log) |
| 重新生成及依赖复验 | [CubeMX 日志](../../build/G1-evidence/cubemx-regen.log) · [隔离 Debug](../../build/G1-evidence/cubemx-debug.log) · [隔离 Release](../../build/G1-evidence/cubemx-release.log) · [JSON 增量](../../build/G1-evidence/json-incremental.log) |
| 后续板级操作 | [G1 实机验收](hardware.md) · [S01 寄存器与 Option Bytes](../../USER/S01-hardware.md) |

## 离线复验命令

在工程根目录运行。工具链为 GNU Arm GCC 13.2.1、Ninja、CMake、Python 3 和用于主机测试的原生 C 编译器。

```sh
cmake --preset Debug -B build/G1-Debug -DS01_SELF_TEST=OFF -DG1_SELF_TEST=OFF
cmake --build build/G1-Debug
cmake --preset Release -B build/G1-Release -DS01_SELF_TEST=OFF -DG1_SELF_TEST=OFF
cmake --build build/G1-Release
cmake --preset Debug -B build/G1-SelfTest -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON
cmake --build build/G1-SelfTest
cmake --preset Release -B build/G1-SelfTest-Release -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON
cmake --build build/G1-SelfTest-Release
python3 -B tools/tests/test_g1.py
python3 -B tools/tests/verify_g1_elf.py build/G1-Debug build/G1-Release build/G1-SelfTest build/G1-SelfTest-Release
```

用 CubeMX 6.14.0 在工程副本生成代码，保留 USER CODE。PendSV 和 HardFault 的生成开关保持关闭，SysTick 钩子留在生成文件的 USER 区。重新生成后应用 S01 的现有供电补丁，再运行构建。当前工程无需应用其他生成补丁。

```sh
git -c core.whitespace=cr-at-eol apply --check USER/BSP/system/cubemx-power.patch
git -c core.whitespace=cr-at-eol apply USER/BSP/system/cubemx-power.patch
```
