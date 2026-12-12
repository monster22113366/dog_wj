# G3.1 离线测试报告

## 主机测试

| 命令或证据 | 结果 |
|---|---|
| `python3 -B tools/tests/test_g1.py` | 10/10。覆盖 RTOS 静态注册、RTT、固件身份、O01 生成、归档及断连 |
| `python3 -B tools/tests/test_g2.py` | RS485 真实 BSP 主机替身、IM6014 黄金向量、控制及 O01 集成通过。常规和 G2 自测的生产默认配置都处于未映射、未核准、输出抑制 |
| `python3 -B tools/tests/test_g3.py` | 五个生产 C 夹具通过。Motion→Crouch 覆盖切换前、发布后、折叠保持、FOC 编码后 DMA 前、已在途取消、单路锁定、恢复无自动使能及独立 Stand。BMI088 覆盖 1999、2000、2001、2500 µs、按时完成而晚调度、回绕、中止中的旧完成和旧中止确认 |
| `python3 -B tools/tests/g3_1_o01_time.py` | 无断点基准、延迟标记、System 缺帧、无效时间戳及未恢复断点均通过。另以 Dot 原始数据核对 CSV |
| `tools/tests/test_eskf.py` | 生产 ESKF 的合成真值回归通过，含有限差分、重力方向、重采样、扰动和零偏。原始序列与图表附在证据包 |
| `ubsan.log` | G1～G3 以 UndefinedBehaviorSanitizer 和浮点转整数溢出检查复跑通过 |
| `dot_probe_replay.log` | 在原审核快照复现两项固件缺陷，再以更新的结果断言复跑相同生产路径。保留六项历史 P2 回归证据 |

## 五档 ARM 构建

| 配置 | Flash B | AXI `.data + .bss` B | DTCM `.dtcm_bss` B | D2 SRAM 使用 B | 结果 |
|---|---:|---:|---:|---:|---|
| 常规 Debug | 112168 | 11328 | 10000 | 8640 | 通过 |
| 常规 Release | 58480 | 11320 | 10000 | 8640 | 通过 |
| 独立 G3 自测 Debug | 112616 | 11328 | 10000 | 8640 | 通过 |
| S01/G1/G2/G3 联合自测 Debug | 117288 | 11488 | 11152 | 32740 | 通过 |
| S01/G1/G2/G3 联合自测 Release | 61848 | 11488 | 11152 | 32740 | 通过 |

AXI 表项为静态数据，另有 Heap 预留。DTCM 表项含线程栈，另有 1024 B MSP 主栈。联合自测的 D2 高水地址包含 S01 位于末端的探针及中间布局空隙。常规 DMA 与 RTT 段分别为 320 B、8320 B，均在 D2 且对齐。按当前构建的 ELF 查找 `_SEGGER_RTT`，地址仅适用于对应固件。

`verify_g1_elf.py` 五档通过，确认单一 S01 链接脚本、HSE 24 MHz、Cortex-M7 Thumb-2 hard-float、内存边界、DMA/RTT 不重叠、线程静态栈、异常与外设向量、正常和自测符号隔离以及无未定义符号。Release 反汇编保留 STOP 许可到 `rs485_begin` 的关键路径，以及 SPI 完成回调至 DWT 采样。五档 O01 schema 与 G3 原验证产物逐字节一致。

常规 Release 和联合自测 Release 各有一条 RT-Thread `thread.c:797` 的既有 `-Wmaybe-uninitialized` 警告。五档 ELF 均无 `rt_thread_control`，本阶段没有新增编译警告。

## 验收范围

Codex 离线验收通过。有关 FOC 和 STOP 的证据为生产代码经硬件替身提交的实际编码字节及 ELF 静态路径。实机停止确认、故障时序、IRQ 延迟、DMA/DRDY 和线程最坏耗时沿用现有实机待验清单。G3.1 的变更未涉及 IOC 或生成代码，CubeMX 隔离重生成属于阶段 R 的验收关卡。
