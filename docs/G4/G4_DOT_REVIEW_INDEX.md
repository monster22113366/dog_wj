# Dot G4 复验入口

对照基线 `6f3ea85725c07ab895156c382e307a21ca980955` 是 Gate R.1 通过的 265 项工作区冻结提交。G4 工作区未提交。审核对象以 `G4_EVIDENCE.zip` 的 `evidence/G4-source.sha256` 为准。

| 复验目的 | 首选入口 |
|---|---|
| 协议及主机工具 | [V2 协议](MCU_UDP_PROTOCOL_V2.md)、[黄金数据](udp_v2_golden.json)、`tools/network/mcu_udp_v2.py` |
| 架构、USB 和网络 | [实现报告](G4_IMPLEMENTATION_REPORT.md)，`app_init.c`、`app_thread.def`、`usb_ecm.c`、`network_transport.c`、`app_network.c` |
| 轨迹与安全优先级 | [安全报告](G4_SAFETY_REPORT.md)，`app_motor.c` 的 `start_trajectory`、`control_step`、`revoke_network`、`submit_frame` |
| 验收和证据 | [测试报告](G4_TEST_REPORT.md)，G4 证据的 `g4-host.log`、`dot-replay.log`、`verify-elf.log`、`cubemx-compare.log`、轨迹和栈报告 |
| 实机 | [运行手册](G4_RUN_MANUAL.md)、[待验矩阵](G4_HARDWARE_PENDING_MATRIX.md) |

## 命令

在工程根目录运行。脚本只执行离线操作。CubeMX 脚本使用本机指定版本、官方 STM32H7 包和隔离 Xvfb，记录供电补丁恢复过程。

```sh
bash build/G4-evidence/build-matrix.sh
python3 -B tools/tests/test_g4.py
DOG_WJ_TEST_ARM_PREFIX=G4 python3 -B tools/tests/test_g1.py
python3 -B tools/tests/test_g2.py
python3 -B tools/tests/test_g3.py
python3 -B tools/tests/g3_1_o01_time.py
python3 -B tools/tests/test_eskf.py --out build/G4-evidence/eskf
python3 -B build/G4-evidence/replay-dot.py
bash build/G4-evidence/cubemx-verify.sh
python3 -B build/G4-evidence/elf-and-cube.py
```

ESKF 绘图需要 NumPy 和 Matplotlib。G4 主机入口自身使用 UBSan 和浮点转换检查。八组夹具复验沿用 `build/R_1-evidence/dot-fixtures` 中经 Dot 比对的版本。G3.2 原采集可把 `--dot-capture`、`--dot-missing-marker` 指到 R.1 归档 `evidence/o01-current` 对应两份目录。

## 归档说明

工程 `build/G4_EVIDENCE.zip` 含相对 R 的完整源码补丁、两份源码指纹、构建/测试日志、五档固件、ELF/MAP、关键反汇编及 SHA256SUMS。另有 `build/G4_CLOUD_REVIEW.zip`，含正式文档、关键自研源码差异、脚本、代表性测试日志、曲线和指纹。源码审核和硬件实测结论请分别记录。
