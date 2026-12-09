# dog_wj G1 集中实机验收手册

本手册适用于 G1 独立审核通过后的统一实机验收。以下线程与采样参数对应 G1 基线。G2 运行布局及当前构建操作见 G2 手册。[开发报告](development.md) · [G2 集中实机验收](../G2/hardware.md)

## 1 确认板卡与 Option Bytes

核对 MC02 板版次、STM32H723VGT6 丝印、内部 LDO 的 VCAP 接法和 24 MHz 晶振。按板卡资料连接 SWDIO、SWCLK、GND、VTref 与 NRST。使用 CubeProgrammer 的 Option Bytes **Read** 功能记录 `CPUFREQ_BOOST=1` 和 `TCM_AXI_SHARED=00`，也可读取 `FLASH_OPTSR2_CUR`（`0x52002070`），低三位应为 `0x4`。如需调整，按 S01 手册由用户单独确认、手动配置，并在重新上电后只读复查。[S01 接线、供电与 Option Bytes 操作](../../USER/S01-hardware.md)

## 2 构建与烧录

从仓库根目录构建联合自测，烧录和 Ozone 符号文件使用同一构建的产物。

```sh
cmake --preset Debug -B build/G1-SelfTest -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON
cmake --build build/G1-SelfTest
arm-none-eabi-objcopy -O ihex build/G1-SelfTest/dog_wj.elf build/G1-SelfTest/dog_wj.hex
```

通过 CubeProgrammer 手动烧录 HEX，启用写后校验。验证 Debug 与 Release 时使用对应 ELF、MAP 和 schema。烧录后用硬件复位或重新上电执行真正的启动路径。Ozone 附加时选择 STM32H723VG、SWD 和 **Attach & Halt Program**。同时只使用一个探头会话，切换 Ozone 与采集 CLI 前关闭上一会话。

## 3 S01 与 RT-Thread 启动

1. 使用 S01 手册在 `s01_test_run()` 返回后检查完成标记、错误位、时钟寄存器、MPU、I/D-Cache、RAM/ECC 和 DWT。真实 CPU 频率使用独立仪器测量，记录分频推导、`SystemCoreClock` 与测量值。[S01 详细步骤](../../USER/S01-hardware.md#4-在-ozone-验收启动时钟和保护属性)
2. 在 `app_threads_prepare()` 和 `rt_system_scheduler_start()` 检查静态线程装配。联合自测的 `g1probe` 优先级 5、栈 1024 B、时间片 1 Tick。`o01` 优先级 20、栈 1536 B、时间片 1 Tick。idle 由 RT-Thread 管理。常规构建中只注册 `o01`。
3. 在任务线程上下文检查 PSP 位于该线程的栈内。进入异常后使用 MSP。核对 SysTick 在 HAL 和 RT-Thread 初始化前后的推进方式，正常运行时两个 Tick 都会增长。用 Ozone 的 RTOS 感知视图或观察 `rt_current_thread`、`o01_thread`、`g1probe_thread` 检查 ready 与睡眠切换。
4. 核对 `app_runtime_stats.started=1`，运行数秒后对照 `fast_runs` 与 `observer_runs` 的增量，目标约 500 次/秒与 100 次/秒。正常负载下 `release_interval_ticks` 通常为 2，550 MHz 下 `release_interval_cycles` 约为 1,100,000。`worker_cycles` 为验证线程本轮短路径的 DWT 测量。记录 `skipped_releases`、`observer_skipped_releases` 和两个 FP 错误计数。两条自测线程的 FP 计数应保持零。
5. 冷启动和 NRST 各重复。检查 HardFault、MemManage、BusFault、UsageFault 及 `SCB->CFSR/HFSR`。若启动卡住，依次检查 S01 电源和 Option Bytes、`bsp_system_early_init()`、`app_threads_prepare()`、首次 PendSV 和两个入口。栈余量可在暂停时参考 RT-Thread 填充的 `0x23` 图样，结合 PSP 核对。

周期和抢占验收时连续运行数秒后取样。频繁断点会改变 Tick 和 DWT 观测结果。Nano 的 HardFault 处理会保留在 `rt_hw_hard_fault_exception()`，故障上下文和异常寄存器可在 Ozone 中读取。

## 4 RTT 地址和双向链路

使用已烧录固件对应的 `dog_wj.map` 或 ELF 查找 `_SEGGER_RTT` 及两个缓冲区。检查三者的 32 B 对齐，以及是否位于非缓存 D2 `.rtt_buffer` 边界内。以下联合自测路径仅在目标运行对应镜像时适用。

```sh
arm-none-eabi-nm -S -n build/G1-SelfTest/dog_wj.elf | rg '_SEGGER_RTT|_acUpBuffer|_acDownBuffer'
```

在 MCU 自由运行、探头可用时，从工程根目录运行采集 CLI。OpenOCD 调试服务关闭 GDB/Tcl/Telnet，RTT socket 绑定环回地址。默认 CMSIS-DAP USB bulk，J-Link 用 `--probe jlink`。多探头时可传 `--serial`。用 Ctrl+C 结束并保存归档。

```sh
python3 -B tools/telemetry/capture.py --elf build/G1-SelfTest/dog_wj.elf \
  --name g1_accept --probe cmsis-dap --swd-khz 4000 --down-hex 'a5 5a 56'
```

这个命令发送 3 个测试字节到 Down 0。检查自测版 `rtt_rx_bytes` 增加 3，`rtt_last_byte` 为 `0x56`，Up 0 仍能连续通过 CRC 和固件身份检查。常规版保留下行缓冲与 API，由未来的具体消费者使用。探头连通性、SWD 实际速率和线缆条件需现场记录。

## 5 O01 声明与数据验收

1. 使用 `build/G1-SelfTest/telemetry/schema.json` 与同目录的 ELF。检查 `build/captures/` 中对应实验的 `metadata.json`、`system.csv`、`g1.csv` 与 ZIP。正常测试预期 identity 为 `matched`，CRC 错误为零，两个组在稳定区间接近 10 Hz / 25 Hz。对照 `core_hz`、`uptime_ms`、RTOS Tick、线程计数、FP 错误及跳过周期。
2. 在验收副本修改 `tools/telemetry/telemetry_config.json` 中 `g1.hz`，例如由 25 改为 30。重建时检查生成 C、H、schema 和 ELF 一并更新。烧录一致的镜像后复测输出频率。恢复 JSON 并重建验收版本。格式或频率非法时应从生成器看到构建失败。
3. 可用 `python3 -B tools/telemetry/analyze.py build/captures/<实验目录>` 重新解析原始字节。保留原始 `raw.bin`、schema、OpenOCD 日志和归档，便于独立复验。

## 6 无主机与缓冲区满

1. 停止采集并关闭同一 SWD 会话，让 MCU 自由运行 15 秒以上。两组约产生 3 KiB/s，Up 0 约几秒填满。之后读取 `rtt_dropped` 与 `fast_runs`。预期丢帧计数增长，500 Hz 线程持续运行，GPIO/RTOS 活动不依赖主机读取。
2. 重新连接并另建一次采集。确认发生丢帧时的序号缺口与丢帧变化合理，接收的完整帧仍能通过 CRC。停止 OpenOCD 或断开探头时，CLI 应退出并保存失败原因与已有原始记录。
3. 若状态不匹配，先对比烧录产物与当前 ELF/schema。找不到控制块时检查固件是否到达 `rtt_transport_init()`、`_SEGGER_RTT` 地址、D2 时钟和 CRC 读取所需的 SWD 连接。无法收到刷新帧时检查 O01 线程是否已调度、传输会话是否被其他程序占用、本机端口、探头型号和 SWD 速率。

验收结果记录板版次、固件哈希、上电/复位方式、Option Bytes、探头和仪器、RTOS 线程计数、Fault 状态以及原始采集归档。
