# HW-R01 实机经验与源码调查

正式工作区从冻结提交 `de2d01458f2d5e9c6fb63e67019ea9a54f3234a9` 开始。只读台架 `im6014_test` 的目录没有 Git 元数据，`evidence/source-commit.txt` 记录的是其引用来源。调查以当前实测目录的源码、旧版备份、主机测试及用户给出的实机结果为依据。部分台架 README 和 TEST_REPORT 仍描述早期 IMT1 与一次性授权，IMT2 及 Token 移除按实际 `udp.c`、`app_network.c`、`udp_test.py` 判定。

| 台架经验 | dog_wj 实际状态与判定 |
|---|---|
| 单轴首次 FOC 可能返回 STOP，台架加入 35 ms 进入阶段 | 冻结版生产 Motor 夹具复现 `reason=2`、STOP epoch 增加、会话撤销，零位当拍仍有效。整机需逐轴当前代际确认、零力矩进入及统一启动轨迹 |
| 台架去掉 RNG Token 后 UDP 恢复 | IMT2 与正式 V2 的用途不同。正式工程依赖 boot ID 做冷启动旧包隔离。现有代码、板级资料及时钟配置没有可证明跨完全掉电延续的计数源。UID 固定，RT Tick、DWT、普通及备份 SRAM/RTC 不能无条件保证。保留 RNG 并修复 HSI48 就绪及错误恢复 |
| 台架缩短授权路径并调整限位 | 正式 Motion 按最新绝对目标更新，Stand 锁存最终目标。台架脉冲时间、固定输出轴限幅、相对位置包络及一次性 STOP 锁存属于独立试验 |
| RS485 时间戳与切换 | 两路 6 Mbit/s、DMA、DE、UART TC 与 RX 完成分别采样，前者和 RX 都须在事务期限内。取消之后按 DMA 释放、TC 和静默恢复，超时可锁定物理总线。APP 按 Bus 和电机 ID 配对，沿用 MCU RT Tick 与 DWT 回绕差 |
| A/B 交换恢复现场通信 | 两工程引脚一致。dog_wj USART2 PD5/PD6/PD4，USART3 PD8/PD9/PB14。实机先核对板卡原理图、连接器、A/B、参考地和终端。UART 配置无须随接线经验变更 |
| IM6014 编解码和 SI | 20/26 B、CRC 校验范围、ID、STOP/FOC、电机侧量化、故障及 watchdog 一致。生产用输出轴 q/dq 与力矩限制，内部按方向、转子零位和 38/3 转换。反馈力矩按减速比理想换算 |
| USB ECM 拔插与恢复 | 正式 BSP 将 USB reset、unmount、suspend、alt 失效作用到链路代际和 Motor 撤权。lwIP 清理接收队列和 ARP 项；TX busy 只影响发送。继续用 TinyUSB 0.21.0、lwIP 2.2.1、NO_SYS 单 Network 线程 |
| 550 MHz 与启动失败 | dog_wj HSE 24 MHz，PLL1 M=3、N=68、FRACN=6144、P=1，CPU 550 MHz。PLL3 Q 提供 48 MHz USB。LDO 在 reset 中设置，TCM/AXI 依赖正确 Option Bytes。现有 early init 在 AXI 及 550 MHz 前检查 CPUFREQ_BOOST 和 TCM_AXI_SHARED。H0 首先只读核对，RTT 尚未初始化时按 PC、LR 和寄存器定位 |

台架 100 Hz 单轴结果支持上述差异判断。整机双路 12 轴在 500 Hz 控制、250 Hz STATE、50 Hz TARGET 下的及时性和物理停止待验。
