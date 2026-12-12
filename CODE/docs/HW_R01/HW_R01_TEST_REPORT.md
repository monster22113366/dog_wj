# HW-R01 离线验收报告

整改前基线为 `de2d01458f2d5e9c6fb63e67019ea9a54f3234a9`。整改后范围以证据包中的 `identity/changed-paths.txt`、SHA-256 清单和补丁为准。各项结果均为离线验证。

## 原始复现与十二轴闭环

冻结源码的首个 FOC 事务收到 CRC 正确的 STOP 回包后，经实际 `im6014_take` 解码和 Motor 接收路径判为链路故障，`reason=2`、STOP epoch 递增、网络控制许可撤销，零位在该次复现中仍有效。原 RNG 生产代码的寄存器替身在 `SEIS` 已锁存时查询 100 次，均未恢复。重放入口为 `evidence/replay-baseline.sh`。

整改后，`tools/tests/hw_r01_motor.c` 从正常禁能启动，通过真实 IM6014 编解码和双路异步宿主传输替身建立十二轴 STOP 校准，覆盖 Mode 1、ENTER_FOC、起立、READY、连续变化的 Motion 目标、下蹲、折叠保持、禁能和新会话重新起立。夹具保留真实 Motor、Network 和 UDP 业务路径，合成电机反馈。测试包含两路确认错时、首包及连续 STOP、未齐全或陈旧确认、超时、真实故障位、通信超时、USB 断开、指令超时、急停、遥控撤权、旧 epoch 回包、ACTIVE 后异常 STOP、同目标续租和最终 DMA 提交前撤权。轨迹采样 `evidence/trajectory.csv` 包含角度、角速度、到位和 STOP epoch，反馈为合成值。

| 事务 | 关节线包样例 | 整数力矩 |
|---|---|---:|
| STOP | `fe ee 00 00 00 00 00 00 00 00 00 00 00 00 00 00 80 46 20 79` | 0 |
| ENTER_FOC | `fe ee 90 00 00 00 00 00 00 00 00 00 00 00 00 00 ee 08 c8 8f` | 0 |
| ACTIVE | `fe ee 90 00 01 00 00 00 00 00 00 00 00 00 00 00 88 a2 c8 7d` | 1 |

USB BSP 寄存器替身覆盖 HSI48 未就绪、RNG 未使能、有效非零值、历史错误、当前种子或时钟错误、零值、限频复位及恢复。Network 夹具覆盖 boot ID 待生成时保持禁能、USB 重连保持同一 boot ID、模拟 MCU 冷启动使用新的 ID、拒绝前次启动的包。真实 H723 启动和彻底断电后的熵源表现列入 H2 待验。

## 历史回归与复跑入口

| 验收项 | 结果 | 包内证据 |
|---|---|---|
| `python3 -B tools/tests/test_g1.py` | 10 项通过，含线程注册、时基和 RTT | `evidence/g1.log` |
| `python3 -B tools/tests/test_g2.py` | 双路异步 RS485、映射、零位、限位、量化和 O01 通过 | `evidence/g2.log` |
| `python3 -B tools/tests/test_g3.py` | BMI088 2 ms 截止、SBUS、姿态、Motor、STOP 和 O01 通过 | `evidence/g3.log` |
| `python3 -B tools/tests/test_g4.py` | 14 组通过，含生产编解码、G4.1 三项、HW-R01、USB 和 lwIP | `evidence/g4.log` |
| UBSan | G2/G3 专项、G4 与十二轴夹具通过 | `evidence/g2-ubsan.log`、`evidence/g3-ubsan.log`、`evidence/g4.log`、`evidence/foc.log` |
| ESKF 与 G3.2 主机时间质量 | 通过，含原始帧、schema 和 CSV 核对 | `evidence/eskf.log`、`evidence/g32-time.log` |
| Dot 八组历史夹具 | 原安全断言通过。全链路首个 FOC 从 8 counts 改为 0，随之更新 CRC，STOP 字节一致。旧观测字段及时间序列保持 | `evidence/dot-history.log`、`evidence/dot/` |

V2 STATE 169 B、TARGET 76 B、原六种对外模式、40 ms 引用和 60 ms 指令边界均通过。真实 lwIP 宿主测试覆盖 ARP、ICMP、UDP、有限 RX、TX 背压及代际清队列。O01 新组 11、12 的名义附加流量为 `(70+20)×25 + (13+20)×5 = 2415 B/s`，各组全开时名义总计 34 370 B/s。既有 RTT 满环、非阻塞及时间质量测试通过。

## ARM、ELF/MAP 与隔离重生成

| ARM 配置 | Flash 二进制字节数 | ELF/MAP |
|---|---:|---|
| Debug | 175752 | 通过 |
| Release | 88616 | 通过 |
| OnlySelfTest | 176232 | 通过 |
| SelfTest | 179752 | 通过 |
| SelfTest-Release | 91000 | 通过 |

检查了 Flash、AXI、DTCM、ITCM、D2、DMA/RTT、线程栈及 USART 和 USB IRQ。D2 的 DMA 区 320 B，RTT 区 8320 B。Debug/Release 的 DTCM 静态业务区均为 10104 B，Network 栈仍为 4096 B。lwIP 使用 8192 B 堆和 6 个 1536 B 的 pbuf pool 缓冲，USB 控制器 FIFO 深度为 1024 个 32 位字。`-fstack-usage` 记录的 Network 单函数静态栈帧为 Debug 1824 B、Release 1952 B。动态栈高水位、IRQ 延迟及真实并行负载仍归 H6 验收。

CubeMX 6.14.0 和 STM32Cube H7 V1.12.1 在隔离目录生成，应用工程现有电源补丁后重建 Debug、Release。两档各自与工作区构建逐字节匹配 HEX、Flash 二进制、O01 schema、O01 生成 C。核对了生成的时钟、GPIO、DMA、SPI、UART、IRQ、链接和 USB 接合源码，以及两档实际 OTG HS 中断向量。Release 清建保留 RT-Thread `thread.c:797` 的 `rt_err` 可能未初始化警告。本轮编译未出现其他警告。证据见 `evidence/verify-elf.log`、`evidence/cubemx-compare.log`、`evidence/regen-build-*.log`、`evidence/stack-*.log` 和 `arm/`。

完整证据及精简复审包位于 `build/HW_R01_EVIDENCE.zip` 和 `build/HW_R01_CLOUD_REVIEW.zip`。两包内各有 `SHA256SUMS`。正式十二轴 Profile、40 ms 候选切换窗、断电启动 ID、物理 STOP 和 500/250/50 Hz 并行性能待实机验证，见 [实机待验](HW_R01_HARDWARE_PENDING.md)。
