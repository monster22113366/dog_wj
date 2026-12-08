# dog_wj G1 系统基础设施开发报告

G1 在 `main` 的 S00 基线 `63b124e` 与未提交的 S01 工作区上完成。运行路径从 STM32H723 复位、RT-Thread 线程启动、O01 采样编码一直连接到 RTT 和上位机归档。离线构建、链接检查及主机测试已完成，交付给 Dot 独立审核。板级验证按集中实机验收计划执行。[审核资料索引](README.md) · [实机验收手册](hardware.md)

## S01 继承检查

开工状态包含 S01 对根 CMake、`Src/main.c`、`dog_wj.ioc` 和 `USER/` 的改动。原始四种 ELF/MAP、日志和开工状态保存于 `build/G1-evidence/s01-baseline/`。G1 复验覆盖了 STM32H723 hard-float、24 MHz HSE 定义、原 S01 PLL/VOS0 配置、主栈位置、AXI/APB 时钟参数、单一自主链接脚本、向量表及 ECC 首写顺序。S01 自测在两种优化级别的集成构建中仍在调度启动前运行。[S01 报告](../../USER/S01-development.md) · [开工状态](../../build/G1-evidence/s01-baseline/workspace.txt)

启动汇编、MPU、两级 Cache 和 DWT 沿用 S01。链接脚本新增 `__flash_resident_end__`，让 O01 固件 CRC 明确覆盖 Flash 常驻镜像和 `.data` 加载镜像，避开两者之间可能存在的对齐空洞。D2 SRAM 时钟和 ECC 初始化仍先于 RTT 控制块初始化。

## 系统初始化

1. S01 复位代码先完成供电就绪、MSP、MPU 和 SRAM ECC，再进入 C 运行时。`main()` 初始化 HAL、系统时钟、I/D-Cache、DWT 和 GPIO，测试构建在这里执行 S01 自测。
2. `app_runtime_start()` 初始化 RTT 控制块和 O01 发送绑定。O01 生成当前固件和 schema 的身份值，供主机拒绝错误镜像。
3. APP 初始化 RT-Thread 硬定时器、内核调度器、所有自主线程对象和 ready 队列，再初始化内核 idle 线程。集中注册返回的错误进入 `Error_Handler()`。所有自主 TCB 初始化完成后才逐一调用 `rt_thread_startup()`。
4. BSP 在关中断下使能 RT-Thread Tick 门控并启动调度器。Nano 端口设置 PendSV、恢复 MSP 到向量表栈顶，首切换恢复目标 PSP 后进入应用线程。

HAL 负责 1000 Hz SysTick 的配置和时钟切换后重装，同一 `SysTick_Handler` 先调用 `HAL_IncTick()`，调度就绪后再执行 `rt_interrupt_enter()`、`rt_tick_increase()`、`rt_interrupt_leave()`。因此启动阶段 HAL 超时可正常计时。CubeMX 保留 SysTick 和 SVC 入口，Nano GNU Cortex-M7 端口提供 PendSV 和 HardFault。SVC 入口为 CubeMX 保留的处理函数。HAL 配置 NVIC Priority Group 4，端口将 SysTick 和 PendSV 设为最低优先级 15。异常入口、PSP/MSP 和 FPU 上下文指令已从链接产物核对。供应商汇编声明 `.cpu cortex-m4`，本工程使用其 Cortex-M7 端口目录下的 Thumb-2 指令实现，编译和 ELF 仍采用 Cortex-M7 及 FPv5-D16 hard-float。[RT-Thread Nano 源码](https://github.com/RT-Thread/rtthread-nano)

## APP 线程与周期

APP 使用 RT-Thread 单级抢占式调度。集中注册的完整声明如下。[实际线程表](../../USER/APP/scheduler/app_thread.def)

```c
/* ID, entry, stack bytes, priority, time slice ticks, stack memory */
#ifdef G1_SELF_TEST
THREAD(g1probe, app_probe_thread,    1024,  5, 1, DTCM)
#endif
THREAD(o01,     app_observer_thread, 1536, 20, 1, AXI)
```

| 线程 | 生效条件 | 运行方式 | 静态栈 |
| --- | --- | --- | --- |
| `o01` | 默认 | 10 ms 观察周期，更新状态并采样、编码、发送 O01 | AXI，1536 B |
| `g1probe` | `G1_SELF_TEST=ON` | 2 ms 验证周期，记录运行次数、周期、DWT 局部耗时及跳过周期 | DTCM，1024 B |
| RT-Thread idle | 内核管理 | 仅在 ready 队列无更高优先级线程时运行 | AXI，384 B |

APP 线程栈 8 B 对齐。较小的数值表示更高优先级。自测构建在等待前后使用 `s16` 中的线程专属值检查 FP 上下文，计数结果经 O01 暴露。两条线程直接调用各自的业务步骤，按绝对截止时间使用 `rt_thread_delay_until()`。无符号差值处理 Tick 回绕，比较跨度限制为半个计数范围。晚到时仅处理最近到期的周期，执行过程中跨过的截止时间直接跳过并记数。O01 为跳过的采样机会保留序号缺口，每组每次最多编码一帧。

当前线程都是周期驱动。内核配置保留静态信号量和互斥量支持，后续事件驱动线程通过原生同步机制等待，硬件 DMA 和中断继续归相应 BSP 所有。

## RTT 和 O01 接口

- 公共 RTT 由 `rtt_transport_init()` 初始化一次。`rtt_transport_write()` 同步复制一整个缓冲区，空间不足时立即返回并累计丢帧。`rtt_transport_read()` 消费 Down 0。`rtt_transport_stats()` 读取统计。当前 MCU 的读写和统计都由 O01 线程执行，SWD 主机按方向更新对端环指针。
- 保留 `dog_test` 的 Up 0 V1 二进制流和 Down 0。Up 0 为 8192 B，Down 0 为 16 B，环形缓冲各留一个空位。两个缓冲和 72 B 控制块都在 D2 非缓存 `.rtt_buffer`，对象按 32 B 对齐，实际段占 8320 B。常规构建 `_SEGGER_RTT=0x30000000`，S01/G1 联合自测为 `0x30000040`。主机按同一 ELF 的符号定位。
- `telemetry_init(write, context, core_hz)` 装配消费方定义的发送回调。`telemetry_poll()` 使用生成的快照和编码器。DWT 时间基准在 O01 首次运行时建立，长停顿导致回绕无法判定时将时间标为不可用。通道 0 专用于遥测，RT-Thread console 关闭。
- `tools/telemetry/telemetry_config.json` 声明采集字段和频率。Ninja 生成同构建目录下的 C、H、schema 并编译生成 C。`system` 为 10 Hz，负责镜像身份与健康计数。`g1` 为 25 Hz，读取真实线程和系统观测量。V1 帧、CRC16、增量解码和归档沿用参考实现。O01 的 `attempts[0]` 放在 DTCM，主机通过 SWD 读取新鲜的捕获水位。
- `tools/transport/openocd_rtt.py/.cfg` 管理环回 TCP、OpenOCD 和调试器选择，O01 CLI 管理采集身份、会话、CSV 和 ZIP。`dog_test` 的参考路径是 CMSIS-DAP USB bulk。G1 增加了同一 OpenOCD 传输的 J-Link 选项，已用模拟命令检查配置，探头连通性待实机确认。

## 文件与来源

| 路径 | 用途 |
| --- | --- |
| `CMakeLists.txt`、`cmake/g1.cmake` | 显式列出 G1 源码及 JSON 生成依赖，添加 `G1_SELF_TEST` |
| `dog_wj.ioc`、`Src/main.c`、`Src/stm32h7xx_it.c`、`Inc/stm32h7xx_it.h` | 应用入口及唯一的中断接入 |
| `USER/BSP/rtthread/`、`USER/Linker/stm32h723_s01.ld` | 内核配置、Tick 门控及 Flash 身份边界 |
| `USER/APP/scheduler/`、`USER/APP/system/` | 静态线程资源与统一启动、直接调用的周期流水线 |
| `USER/Component/transport/`、`USER/Component/telemetry/` | RTT 公共适配、V1 遥测核心 |
| `USER/Component/SEGGER_RTT/RTT/`、`USER/Component/RT-Thread/` | 第三方源文件与许可证 |
| `tools/transport/`、`tools/telemetry/`、`tools/tests/` | 主机传输、代码生成、采集归档与离线验证 |

SEGGER RTT 来自 `dog_test` 中保留的官方 **V8.58.0**，上游提交 `4d8feab3150f86f37a9d323ddc88d6cdf5673072`，许可证为 SEGGER 随库附带的单条款许可。RT-Thread 来自本机 `Projects/ELECT/extern_project/rt-thread-nano/rtthread-nano-master/rtthread-nano-master/rt-thread` 的 **Nano 4.1.1**，采用 Apache-2.0。保留上游目录层级和同名源码，板级配置在 BSP。O01 参考 `dog_monster/dog_test` 的 `7aabbc3` 工作区版本，移植脚本和线协议保持工程内使用。参考工程以只读方式使用。[SEGGER 上游版本](https://github.com/SEGGERMicro/RTT/releases/tag/V8.58.0) · [SEGGER 许可证](../../USER/Component/SEGGER_RTT/LICENSE.md) · [Nano 上游版本](https://github.com/RT-Thread/rtthread-nano/releases) · [Nano 许可证](../../USER/Component/RT-Thread/LICENSE)

## 离线验收结果

| 构建 | Flash 链接占用 | D2 占用 | 自测 |
| --- | ---: | ---: | --- |
| `G1-Debug` | 20624 B | 8320 B | 关闭 |
| `G1-Release` | 12272 B | 8320 B | 关闭 |
| `G1-SelfTest` | 24352 B | RTT 8320 B，另有 S01 探针 | S01 与 G1 |
| `G1-SelfTest-Release` | 14816 B | RTT 8320 B，另有 S01 探针 | S01 与 G1 |

四种 ELF 均确认单一链接脚本、强异常入口、硬浮点 ABI、静态栈范围、D2 段不重叠和无未定义符号。MSP 保持 S01 的 1 KiB。测试版的 D2 区域百分比含 SRAM2 尾部探针前的空隙。标准 Debug/Release presets 也完成构建。Debug 两种配置无编译警告。Release 两种配置各保留一条 Nano `rt_thread_control()` 的 `-Wmaybe-uninitialized`，涉及关闭非静态线程时的返回值。G1 使用静态线程，最终 ELF 段回收了此函数，供应商源码保留原样。

主机测试通过 7 项。覆盖静态注册及错误路径、周期回绕与跳过、真实 SEGGER C 环的帧完整性和双向访问、O01 C/Python 编解码、CLI 归档、断开诊断与错误配置。隔离副本验证修改采集频率会重新生成 schema 并重链接，错误频率会让实际 Ninja 构建失败，恢复 JSON 可复现原产物。模拟 OpenOCD 配置核对了两种探头的符号解析且没有访问硬件。[功能测试](../../build/G1-evidence/offline-functional.log) · [ELF 与反汇编](../../build/G1-evidence/elf-map.log) · [JSON 增量构建](../../build/G1-evidence/json-incremental.log)

CubeMX 6.14.0 已在隔离副本重新生成。保留了 USER CODE 钩子和集中线程表。生成结果继续由 RT-Thread 处置 PendSV/HardFault，生成的 SysTick 入口仍先调用 HAL 再走门控。应用 S01 供电补丁后，Debug、Release 的 Flash HEX 和 schema 分别与工作区对应产物逐字节一致。CubeMX 的 MEMORYMAP 配置提示仍存在，生成和离线构建均完成。[重新生成日志](../../build/G1-evidence/cubemx-regen.log) · [隔离 Debug](../../build/G1-evidence/cubemx-debug.log) · [隔离 Release](../../build/G1-evidence/cubemx-release.log)

## 实机前置条件

首次烧录前须核实 MC02 板版次、VCAP 内部 LDO 连接、24 MHz HSE 以及 `CPUFREQ_BOOST=1`、`TCM_AXI_SHARED=00`。实际 550 MHz、RAM/ECC、MPU/Cache、DWT、调度周期、FPU 保持和 SWD 采集待测。独立审核待 Dot 执行。工作区保留所有改动，Git 仍位于 `63b124e`。
