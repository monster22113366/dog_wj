# dog_wj S01 MCU 系统基础设施开发报告

S01 基于 `main` 的 S00 基线 `63b124e`。Debug、Release 和两种优化级别的可选实机测试固件已通过离线构建与 ELF/MAP 检查。CubeMX 6.14.0 已在临时工程副本上完成重新生成和构建。实机验收使用单独的操作手册。[S01 实机验收手册](S01-hardware.md)

## 文件与接口

| 文件 | 变更 |
| --- | --- |
| `dog_wj.ioc`、`Src/main.c` | 关闭 CubeMX Cache 初始化生成。保留 S00 PLL、总线分频与 SysTick 设置。在 USER CODE 接入系统初始化和可选测试。 |
| `CMakeLists.txt` | 选用 S01 链接脚本，向 HAL 与 CMSIS 传播 `HSE_VALUE=24000000UL`，替换生成的堆实现，提供默认关闭的 `S01_SELF_TEST`。 |
| `BSP/system/reset.s` | 强符号 `Reset_Handler` 接管复位。沿用 CubeMX 向量表和 CMSIS `SystemInit()`。 |
| `BSP/system/system.c/.h` | `bsp_system_early_init()` 在 C 运行时前检查 Option Bytes、配置 Flash 编程延迟和 MPU、打开 D2 RAM 时钟并清零自定义段。`bsp_system_init()` 在时钟建立后启动 Cache 和 DWT。 |
| `BSP/system/sysmem.c` | `_sbrk(ptrdiff_t)` 使用 AXI 堆边界，越界时返回 `ENOMEM`。 |
| `BSP/system/cubemx-power.patch` | 重新生成后恢复一次性供电配置及 VOS0 就绪条件。 |
| `BSP/dwt/dwt.c/.h` | `dwt_init()`、`dwt_get_cycles()`、`dwt_elapsed_cycles(start)`、`dwt_cycles_to_us(cycles)`。 |
| `Linker/stm32h723_s01.ld` | 独立的内存布局与链接期边界检查。S00 的 `STM32H723XG_FLASH.ld` 原样保留。 |
| `Tests/s01/s01_test.c/.h` | `s01_test_run()` 及 Ozone 可观察的 `s01_result`。仅在测试构建中接入。 |

## 时钟和供电

- HSE 为 24 MHz，PLL1 输入为 `24 / 3 = 8 MHz`，使用 8～16 MHz 输入档和 Wide VCO。VCO 为 `8 × (68 + 6144 / 8192) = 550 MHz`，落在 RM0468 的 PLL1 Wide VCO 范围内。P/Q/R 采用 1/4/2，分别输出 550/137.5/275 MHz。CPU 分频为 1，AHB/AXI 分频为 2，APB1～4 各再除以 2。VOS0 和 CPUFREQ_BOOST 下，550/275/137.5 MHz 分别是 CPU、AHB/AXI、APB 的规格上限。[RM0468 第 8 章](https://docs.dirba.io/rm0468-stm32h723-733-725-735-730/08-reset-and-clock-control-rcc/) · [DS13313 工作条件](https://www.st.com/resource/en/datasheet/stm32h723ve.pdf#page=91) · [DS13313 PLL1 特性](https://www.st.com/resource/en/datasheet/stm32h723vg.pdf#page=118)
- 在 Run* 阶段用无栈汇编选择 S00 的内部 LDO 模式并等待 `ACTVOSRDY`，随后才写 SRAM。生成的时钟函数设置 VOS0，等待 `VOSRDY`、`ACTVOSRDY` 和实际 `ACTVOS=VOS0` 后才启动 PLL。HAL 在切换到高速前设置 Flash `LATENCY=3`，BSP 预先设置 `WRHIGHFREQ=11`。[RM0468 第 6 章](https://docs.dirba.io/rm0468-stm32h723-733-725-735-730/06-power-control-pwr/) · [RM0468 Flash 等待周期表](https://docs.dirba.io/rm0468-stm32h723-733-725-735-730/04-embedded-flash-memory-flash/#read-access-latency)
- `Inc/stm32h7xx_hal_conf.h` 默认值为 24 MHz，生成的 `Src/system_stm32h7xx.c` 有带 `#if !defined` 的 25 MHz 回退。CMake 对两个编译单元提供同一个 24 MHz 定义，离线检查了实际编译命令。HAL 切换时更新 `SystemCoreClock` 并重载 SysTick，目标 `LOAD=549999`、1000 Hz。可选测试再独立调用 CMSIS 的 `SystemCoreClockUpdate()`，保留两次软件计算的结果供比对。

## 内存布局和初始化

| 区域 | 起始地址 | 容量 | 分配 |
| --- | --- | ---: | --- |
| Flash | `0x08000000` | 1024 KiB | 向量、代码、常量、C 初始化数组及 `.data` 的加载镜像 |
| ITCM | `0x00000000` | 64 KiB | 保留，测试构建放置 8 B 探针 |
| DTCM | `0x20000000` | 128 KiB | 低地址 `.dtcm_bss`，主栈 `[0x2001fc00, 0x20020000)` |
| AXI SRAM | `0x24000000` | 320 KiB | `.data`、`.bss`、`.heap`，上界 `0x24050000` |
| D2 SRAM1 | `0x30000000` | 16 KiB | 两个相邻银行组成 32 KiB 公共池 |
| D2 SRAM2 | `0x30004000` | 16 KiB | 同一公共池，测试构建保留尾部的独立探针地址 |
| D3 SRAM4 | `0x38000000` | 16 KiB | 保留，测试构建放置 4 B 探针 |

AXI 的 320 KiB 依赖 `TCM_AXI_SHARED=00`。复位代码在访问共享 AXI 银行与切换高速前只读检查 `FLASH->OPTSR2_CUR`，低三位须为 `100b`，否则停在 `Error_Handler`。CPUFREQ_BOOST 打开时，ITCM/DTCM 的 ECC 停用，AXI 和 AHB SRAM 的 ECC 仍生效。[RM0468 SRAM 与 ECC](https://www.st.com/resource/en/reference_manual/dm00603761.pdf#page=140) · [RM0468 Option Bytes](https://docs.dirba.io/rm0468-stm32h723-733-725-735-730/04-embedded-flash-memory-flash/)

1. 复位向量装载初始 MSP。汇编无栈退出 Run*，随后用 32 位写清零保留栈区，以 DSB 完成首批访问。
2. CMSIS `SystemInit()` 建立复位时钟和 FPU 状态。BSP 检查 Option Bytes、设置 VTOR 和 MPU。打开 D2 SRAM1/2 时钟并回读 RCC，再按 32 位清零 `.dtcm_bss`、`.dma_buffer`、`.rtt_buffer` 的实际范围。
3. 汇编在 D-Cache 关闭时，用对齐的 64 位 `STRD` 写入整个 AXI 区域，为每个 ECC 字建立初值，同时覆盖堆和缓存行末尾。随后从 Flash 按 32 位恢复 `.data`，执行 DSB、`__libc_init_array()` 和 `main()`。可选 ITCM/SRAM2/SRAM4 探针由测试代码进行全宽首次写入。[AN5342 RAM ECC](https://www.st.com/content/st_com/en/technical-documents/an5342--how-to-use-error-correction-code-ecc-management-for-internal-memories-protection-on-stm32-mcus-stmicroelectronics_asset/chunk-001-topic-an5342-ecc-overview.html) · [Cortex-M7 AXIM 传输](https://support.arm.com/documentation/ddi0489/latest/memory-system/axim-interface/axim-interface-transfers)
4. `HAL_Init()` 建立初始 SysTick，`SystemClock_Config()` 切换 PLL 并更新 SysTick。BSP 调用 CMSIS 的 I/D-Cache 启用例程，由其失效缓存并执行屏障，然后启用 DWT。裸机 SysTick 由 HAL 维护。

特殊段为 `NOLOAD`。使用 `.dtcm_bss[.*]`、`.dma_buffer[.*]` 或 `.rtt_buffer[.*]` 放置零初值对象。链接边界分别为 `__dtcm_bss_start__/end__`、`__dma_buffer_start__/end__` 和 `__rtt_buffer_start__/end__`。DMA 和 RTT 分段的首尾都按 32 B 对齐并依实际对象顺序放置。每个 DMA 对象若要求独立的 32 B 对齐，声明时也应指定 `aligned(32)`。

链接器限制各银行容量，检查 Flash 加载镜像、AXI 堆最小值 512 B、DTCM 与主栈边界以及 D2 共享池边界。默认堆占用 `[__heap_start__, __heap_end__)`，供 newlib 通过 `_sbrk` 按需划分。保留栈大小沿用 S00 的 1 KiB 设置。链接会拒绝 `.RamFunc`，直到工程明确配置可执行 RAM 的加载和运行地址。

## MPU、DMA 和调试访问

| Region | 地址与大小 | Normal 属性 | 执行权限 |
| ---: | --- | --- | --- |
| 0 | `0x08000000`，1 MiB | WT，非共享，只读 | 允许 |
| 1 | `0x00000000`，64 KiB | NC，非共享，读写 | 允许 |
| 2 | `0x20000000`，128 KiB | NC，非共享，读写 | XN |
| 3 | `0x24000000`，256 KiB | WBWA，非共享，读写 | XN |
| 4 | `0x24040000`，64 KiB | WBWA，非共享，读写 | XN |
| 5 | `0x30000000`，32 KiB | NC，共享，读写 | XN |
| 6 | `0x38000000`，16 KiB | NC，非共享，读写 | XN |

`PRIVDEFENA=1` 让未覆盖的特权访问沿用 Arm 默认映射，包括 XN Device 外设和 PPB。普通裸机代码以特权级运行，`HFNMIENA=0`。TCM 的 CPU 端口天然绕过 Cache。D2 SRAM 的 Normal NC 属性让 CPU 访问绕过 D-Cache，提交 DMA 数据和描述符时仍须按驱动协议使用内存屏障。[PM0253 MPU 属性表](https://www.st.com/resource/en/programming_manual/pm0253-stm32f7-series-and-stm32h7-series-cortexm7-processor-programming-manual-stmicroelectronics.pdf#page=228) · [AN4838 TCM 和缓存属性](https://www.st.com/content/st_com/en/technical-documents/an4838-introduction-to-memory-protection-unit-management-on-stm32-mcus-stmicroelectronics_asset/chunk-001-topic-an4838-overview.html)

- DMA1/DMA2 内存端口可达 D2 SRAM1/2、AXI 和 SRAM4。USB OTG HS 内部 DMA 可达 D2 SRAM1/2 和 AXI，SRAM4 和 TCM 无该路径。以后启用 USB 内部 DMA 时可优先使用 D2 缓冲区。AXI 上的 CPU 与外设共享对象需进行按缓存行的维护。BDMA 可达 SRAM4，MDMA 可经 AHBS 访问 TCM。实际外设传输需要在对应驱动交付时验证。[RM0468 表 2](https://www.st.com/resource/en/reference_manual/dm00603761.pdf#page=106)
- SWD 通过 AP0 访问 Cortex-M7 调试端口及其内存视图，AP1 接 D3 总线，AP2 接系统调试 APB。调试器读取 AXI SRAM 时可能绕过 CPU 中的脏 Cache 行，应使用 CPU 的测试结果或在需要时先清理相应缓存行。D2 检查放在时钟和 ECC 初始化之后。[RM0468 第 65 章](https://docs.dirba.io/rm0468-stm32h723-733-725-735-730/65-debug-infrastructure/)

DWT 先设置 `TRCENA`，再按 CoreSight `LSR.SLK` 状态写解锁键并设置 `CYCCNTENA`，保留自由运行的计数。无符号差值支持小于一整圈的间隔，550 MHz 时约 7.81 秒。微秒换算使用当前 `SystemCoreClock`，同一测量区间须保持频率稳定。[Arm CoreSight 锁寄存器](https://documentation-service.arm.com/static/5f9009d5f86e16515cdc0417#page=47)

## 离线构建证据

使用 GNU Arm GCC 13.2.1、GNU ld 2.42、CMake 3.28.3 和 Ninja 1.11.1。

| 构建目录 | Flash 链接占用 | `.data` Flash LMA | `.data` / `.bss` 大小 | 堆起点 |
| --- | ---: | --- | --- | --- |
| `build/Debug` | 7320 B | `0x08001c88` | 16 / 32 B | `0x24000030` |
| `build/Release` | 4896 B | `0x08001310` | 16 / 32 B | `0x24000030` |
| `build/S01-Test` | 10120 B | `0x08002720` | 104 / 368 B | `0x240001d8` |
| `build/S01-Test-Release` | 6728 B | `0x080019e0` | 104 / 368 B | `0x240001d8` |

四种构建均包含 ARMv7E-M、Thumb-2 和 FPv5-D16 hard-float 属性。编译命令均使用 `STM32H723xx`。链接命令各有一个 `-T`，向量表中的 PC 指向强 `Reset_Handler`。反汇编确认供电先于 SRAM 写入、AXI 首写使用 `STRD`、系统初始化与 DWT 启用分别调用一次。四种构建均无编译或链接警告及未定义符号。测试构建保留 `_sbrk` 和四个 DWT 接口，常规构建由段回收剔除未调用的函数。

测试构建的 `.dtcm_bss` 为 `0x20000000–0x20000037`。DMA/RTT 段分别从 `0x30000000`、`0x30000020` 起各占 32 B，均为对齐 32 的 ELF NOBITS 段。常规构建三个自定义段为空。GNU ld 的区域统计以最高已分配地址计入间隙，因此位于 DTCM 顶部的栈和测试版 SRAM2 尾部探针会抬高区域百分比。AXI 统计包含完整堆保留区。

向临时链接分别注入超限对象，确认 DTCM 与栈重叠、D2 溢出、AXI 溢出和堆低于最小容量均产生链接错误。每个构建目录保存 `dog_wj.elf`、`dog_wj.map` 和 `s01-build.log`。汇总了 ELF/MAP、符号、反汇编和预期的链接失败输出。[离线验证日志](../build/s01-offline-elf-map.log)

```sh
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
arm-none-eabi-readelf -h -A -SW -lW build/Debug/dog_wj.elf
arm-none-eabi-nm -n build/Debug/dog_wj.elf
arm-none-eabi-objdump -d --disassemble=Reset_Handler build/Debug/dog_wj.elf
```

## CubeMX 重新生成

用 CubeMX 6.14.0 和 STM32Cube FW_H7 V1.12.1 打开 `dog_wj.ioc`，保留用户代码，执行 Generate Code。保持 CubeMX 的 I/D-Cache 开关为 Disabled，由 BSP 在启动时启用。CubeMX 会重新写入 `SystemClock_Config()` 的供电调用和就绪条件。从项目根目录应用下面的小补丁，删除重复的 LDO 配置并补齐实际 VOS0 的等待条件。

```sh
git -c core.whitespace=cr-at-eol apply --check USER/BSP/system/cubemx-power.patch
git -c core.whitespace=cr-at-eol apply USER/BSP/system/cubemx-power.patch
cmake --preset Debug
cmake --build --preset Debug
```

在隔离副本上用 CubeMX 命令行完成原位重新生成，确认 USER CODE 钩子和根 CMake 保留，生成的 `Src/main.c` 仅恢复上述两处内容。应用补丁后 `main.c` 与工作区逐字节一致。隔离副本的 Debug、Release、Debug 可选测试均构建通过，三个 Flash HEX 分别与工作区对应产物逐字节一致。CubeMX 在生成日志中报告 MEMORYMAP 配置文件缺失，随后完成工程生成。[生成日志](../build/s01-cubemx-regeneration.log) · [Debug](../build/s01-cubemx-debug.log) · [Release](../build/s01-cubemx-release.log) · [Debug 可选测试](../build/s01-cubemx-self-test.log)

## 硬件前置条件与待验收项目

- 需按实际 MC02 板版次确认 VCAP 接线、内部 LDO 供电方式和 24 MHz HSE。公开板卡资料可确认 MCU 型号，现有资料不足以确认本板的 VCORE 连接。[达妙 DM-MC02 公开资料](https://github.com/dmBots/DM-MC02) · [ST AN5419 LDO 供电](https://www.st.com/resource/en/application_note/an5419-getting-started-with-stm32h723733-stm32h725735-and-stm32h730-mcu-hardware-development-stmicroelectronics.pdf#page=10)
- 需读回实机 Option Bytes，确认 `CPUFREQ_BOOST=1`、`TCM_AXI_SHARED=00`。实机烧录、冷启动及复位、寄存器读回、RAM/ECC、DWT、Fault 检查和独立频率测量均待执行。本轮工作区保留给用户审阅和建立 S01 Git 基线。
