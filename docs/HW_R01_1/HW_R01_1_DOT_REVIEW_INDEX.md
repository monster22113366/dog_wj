# HW-R01.1 Dot 复验索引

Git 基线 `de2d01458f2d5e9c6fb63e67019ea9a54f3234a9`。HW-R01 审核输入为 Dot 独立证据归档中的 817 项文件，指纹清单 SHA-256 为 `4d925295c74405fa330cdc280149e1a7f98630f0b73380041392d8a6b3643915`。最终完整补丁、相对 Dot 审核输入的增量补丁、变更路径、最终文件指纹及补丁 SHA-256 均在包内 `identity/`。

| 复验入口 | 包内位置 |
|---|---|
| 原始 116/122/123 ms 及整改后真实 UDP 字节 | `dot-before/foc/`、`dot-after/foc/`、`logs/dot-ages-before.log`、`dot-after/ages.log` |
| RNG 原始及整改后替身、网络启动与会话 | `dot-before/rng/`、`dot-after/rng/`、`logs/rng-before.log`、`dot-after/rng.log` |
| 25 Hz O01 原始流、生成 schema 和 Host 解码 | `dot-before/observe/`、`dot-after/observe/`、`logs/o01-before.log`、`dot-after/o01.log` |
| Motor→IM6014→RS485→HAL 和最终 DMA 期限 | `dot-before/foc/hal-run.sh`、`dot-after/hal.log`、`dot-after/window.log` |
| 主机、UBSan、Dot 历史夹具及构建比较 | `logs/`、`scripts/`、`arm/` |

从工程根目录运行 `python3 -B tools/tests/test_g4.py` 可复验常规 HW-R01.1 Motor、会话和 USB 路径。证据包内 `scripts/replay-specialists.sh` 接收整改前、整改后两份源码根路径，对照重跑 Dot 用例。整改前目录可从冻结基线应用原 HW-R01 补丁得到，也可从最终工作区反向应用 HW-R01.1 增量补丁得到。复验产物应在解压后的证据位置或临时目录生成。两份 ZIP 各有内部 `SHA256SUMS`。

交付位于 `build/HW_R01_1_EVIDENCE.zip` 和 `build/HW_R01_1_CLOUD_REVIEW.zip`。改动保留在工作区，等待 Dot 定向复验。
