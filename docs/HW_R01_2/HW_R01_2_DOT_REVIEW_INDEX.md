# HW-R01.2 Dot 定向复验索引

冻结 Git 基线为 `de2d01458f2d5e9c6fb63e67019ea9a54f3234a9`。增量输入为 HW-R01.1 独立审核的 821 项工作区，清单 SHA-256 为 `822f9787db24c64890eb814f790b6cbe923fe00a51fac03a15280f5a6f25f2af`。

证据包位于 `build/HW_R01_2_EVIDENCE.zip`。从冻结源码应用 `identity/HW_R01_1-from-frozen.patch` 取得复现输入，再应用 `identity/HW_R01_2-from-HW_R01_1.patch` 取得整改结果。两阶段和最终文件清单见 `identity/`，可用 `sha256sum -c` 核对。

| 入口 | 包内位置 |
|---|---|
| Dot 原始失败复现 | `dot-original/run-observe-race.sh <HW-R01.1源码根>`、`dot-original/decode-race.py`、`original-decode.log` |
| 当前发布边界与 RTT 满环 | `dot-current/run-observe-race.sh <HW-R01.2源码根>`、`dot-current/decode.py`、`current-decode.log` |
| 回归、资源与再生成 | `g*.log`、`dot-history.log`、`dot-regressions.log`、`verify-elf.log`、`cubemx-compare.log` |
| 实际 ARM 提交顺序 | `g4-disassembly-Debug.log` 的 `control_step` |

运行解码器时传入对应源码根和夹具目录。使用解压目录保存复跑输出。最终工作区待 Dot 定向复验，未提交 Git。本轮未连接硬件或烧录。
