# dog_wj S01 实机验收手册

本手册用于人工验收 STM32H723VGT6 MC02。S01 已完成离线构建与链接检查。以下板级操作和测量待执行。[S01 开发报告](S01-development.md)

## 1. 确认板卡和接线

1. 记录 MC02 的板版次、MCU 丝印和 HSE 晶振标称值。用对应版次原理图或达妙书面说明确认 VCAP 由内部 LDO 驱动、外部器件为相应去耦，并核对 24 MHz 晶振。现有资料不足以确认实际板的 VCORE 接线。供电拓扑待确认时，暂缓启动 S01 固件。[达妙 DM-MC02 资料](https://github.com/dmBots/DM-MC02) · [ST AN5419 LDO 接线](https://www.st.com/resource/en/application_note/an5419-getting-started-with-stm32h723733-stm32h725735-and-stm32h730-mcu-hardware-development-stmicroelectronics.pdf#page=10)
2. 核对板卡手册中的 SWDIO、SWCLK、GND、VTref 和可用的 NRST。板卡使用自身规定的供电。ST-LINK 用于 CubeProgrammer，J-Link 用于 Ozone。开始可用较低 SWD 速率，连接困难时用 NRST 执行 Connect Under Reset。
3. 记录 `DBGMCU->IDCODE` 的器件 ID、硅修订与当前保护状态。STM32H723 的 `DEV_ID` 为 `0x483`，同族芯片可共享此 ID，型号还需核对丝印。[ST ES0491 器件修订](https://www.st.com/resource/en/errata_sheet/es0491-stm32h72xx73xx-device-errata-stmicroelectronics.pdf#page=1)

## 2. 只读检查 Option Bytes

用 STM32CubeProgrammer 连接 SWD，打开 **Option Bytes**，点击 **Read**，保存截图或导出记录。脚本环境可执行下面的只读查看命令。查看原始值时使用 `FLASH_OPTSR2_CUR`（`0x52002070`），低三位预期为 `0x4`。[STM32CubeProgrammer UM2237](https://www.st.com/resource/en/user_manual/dm00403500-stm32cubeprogrammer-software-description-stmicroelectronics.pdf#page=39) · [RM0468 Option Bytes](https://docs.dirba.io/rm0468-stm32h723-733-725-735-730/04-embedded-flash-memory-flash/)

```sh
STM32_Programmer_CLI -c port=SWD -ob displ
```

| 字段 | 位 | 期望值 | 对 S01 的影响 |
| --- | --- | --- | --- |
| `CPUFREQ_BOOST` | 2 | 1 | 允许 VOS0 下运行 550 MHz，ITCM/DTCM 的 ECC 停用 |
| `TCM_AXI_SHARED` | 1:0 | 00 | ITCM 64 KiB，AXI SRAM 320 KiB |

两个值均匹配时，继续准备烧录。需要变更时，由用户确认板卡供电、保留原固件和 Option Bytes 记录，在 GUI 中只编辑这两个字段并核对变更列表，再手动点击 **Apply**。根据工具提示重新加载，随后完全断电再上电，连接并重新 **Read**，同时读回 `OPTSR2_CUR`。如果工具缺少对应字段，先核对芯片选择和 CubeProgrammer 对该芯片的支持。保留原有 RDP、写保护和启动地址设置。S01 固件会在 Option Bytes 不满足要求时进入 `Error_Handler`。

## 3. 构建并烧录验收固件

在工程根目录运行下面的命令。Debug ELF 保留 Ozone 符号。HEX 存放 Flash 镜像，生成后可用 `arm-none-eabi-objdump -h build/S01-Test/dog_wj.hex` 检查加载地址位于 `0x08000000–0x080fffff`。

```sh
cmake --preset Debug -B build/S01-Test -DS01_SELF_TEST=ON
cmake --build build/S01-Test
arm-none-eabi-objcopy -O ihex build/S01-Test/dog_wj.elf build/S01-Test/dog_wj.hex
```

在 CubeProgrammer **Erasing & Programming** 里选择 `build/S01-Test/dog_wj.hex`，启用写后校验，手动执行烧录。HEX 自带地址，使用所需扇区擦除。校验通过后断开 ST-LINK 软件会话，再连接 J-Link。Ozone 设备选 STM32H723VG，接口选 SWD，程序文件选同一构建的 `dog_wj.elf`。用 **Attach & Halt Program** 附加已有固件。[SEGGER Ozone 连接模式](https://www.segger.com/downloads/jlink/UM08025#page=183)

## 4. 在 Ozone 验收启动、时钟和保护属性

用硬件断点检查 `Reset_Handler`、`Error_Handler`、`s01_test_run` 和各 Fault Handler。确认 PC 从 Flash 复位向量进入，初始 MSP 为 `0x20020000`。先冷启动一次，再经硬件 NRST 复位并复测。等到 `s01_test_run` 才打开 RAM Watch，避免调试器在 RAM 尚未初始化时读 SRAM。

| 检查项 | 预期 |
| --- | --- |
| `FLASH->OPTSR2_CUR` | `& 0x7 == 0x4` |
| `PWR->CR3`、`PWR->D3CR`、`PWR->CSR1` | LDOEN=1、BYPASS=0、VOS=ACTVOS=0、VOSRDY=ACTVOSRDY=1 |
| `RCC->CR`、`RCC->CFGR` | HSEON/HSERDY、PLL1ON/PLL1RDY 置位，HSEBYP=0，SWS 选 PLL1 |
| `RCC->PLLCKSELR`、`PLL1DIVR`、`PLL1FRACR`、`PLLCFGR` | 源 HSE、DIVM1=3，DIVR 的 N/P/Q/R 原始字段为 67/0/3/1，FRACN1=6144 且 FRACEN=1，Wide VCO，RGE=3，P/Q/R 输出使能 |
| `RCC->D1CFGR/D2CFGR/D3CFGR` | CPU 除以 1，AHB/AXI 除以 2，四组 APB 除以 2 |
| `FLASH->ACR`、`SysTick` | LATENCY=3、WRHIGHFREQ=3。LOAD=549999。CTRL 的 ENABLE、TICKINT、CLKSOURCE 置位 |
| `RCC->AHB2ENR` | SRAM1EN、SRAM2EN 置位 |
| `SCB->VTOR`、`SCB->CCR` | VTOR=`0x08000000`，IC/DC 位均为 1 |
| `MPU->CTRL` | `0x5`，ENABLE 和 PRIVDEFENA 置位 |
| `CoreDebug->DEMCR`、`DWT->CTRL` | TRCENA=1、CYCCNTENA=1、NOCYCCNT=0。运行一段时间后二次暂停，确认 CYCCNT 有变化 |

暂停核心后，通过 `MPU->RNR` 选择 Region 0～6，核对 `RBAR` 的基地址字段和 `RASR`。只切换选择器，查看后恢复原 `RNR`。

| RNR | RBAR 基地址 | RASR |
| ---: | --- | --- |
| 0 | `0x08000000` | `0x06020027` |
| 1 | `0x00000000` | `0x0308001f` |
| 2 | `0x20000000` | `0x13080021` |
| 3 | `0x24000000` | `0x130b0023` |
| 4 | `0x24040000` | `0x130b001f` |
| 5 | `0x30000000` | `0x130c001d` |
| 6 | `0x38000000` | `0x1308001b` |

## 5. 验收 RAM、DWT 和重复复位

1. 在 `s01_test_run` 入口确认 `s01_result.done=0`。检查 `.dtcm_bss` 及 D2 两个测试字为零。`build/S01-Test/dog_wj.map` 给出各段边界。此构建的 DMA/RTT 各占 32 B，起点分别为 `0x30000000` 与 `0x30000020`。先让测试初始化 ITCM、SRAM2 尾部与 SRAM4 探针，再读取这些探针。
2. 运行到 `s01_test_run` 调用之后。确认 `s01_result.done=0x53303121`、`failures=0`、`cycles>0`，并记录 `elapsed_us`。预期 `us_per_550000_cycles` 约为 1000。测试只写专用对象、自己的栈对象，以及自己通过 `malloc` 申请的块内两个字。堆探针应落在两个 AXI MPU Region 内，主栈探针地址应处于 `[0x2001fc00, 0x20020000)`。
3. 再执行 NRST 与完整断电重启。每次重复记录入口的清零状态和完成标记。避免在运行中打开大段内存的周期读取，尤其是尚未建立 ECC 的空闲 RAM。
4. 记录是否命中 `Error_Handler`、HardFault、MemManage、BusFault 或 UsageFault。正常验收预期 `SCB->CFSR=0`、`SCB->HFSR=0`。如触发异常，记录 PC/LR/MSP、`CFSR`、`HFSR`、`AFSR`、`ABFSR`，在有效位为 1 时再记录 BFAR/MMFAR。冷启动 RAM 排查时记录对应 RAMECC 监控器的状态与失败地址。时钟错误停机时先读 `OPTSR2_CUR` 和 PWR/RCC 状态。

`s01_result.failures` 位序从 0 到 11 依次为时钟、AXI data、AXI bss、AXI heap、DTCM bss、DTCM stack、D2 DMA、D2 RTT、D2 SRAM2、ITCM、D3 SRAM4、DWT。

## 6. 记录独立时钟测量

分别记录三组证据。

1. **寄存器推导。** 读回 PLL 和分频寄存器，用 24 MHz 晶振标称值推导 SYSCLK/CPU 550 MHz、AHB/AXI 275 MHz、APB1～4 137.5 MHz。
2. **固件软件计算。** 记录 `s01_result.hal_core_hz`、`cmsis_core_hz`，两者预期均为 550000000。记录 `hclk_hz=275000000` 和 `systick_reload=549999`。DWT 的微秒结果使用这里的 CPU 频率。
3. **独立时间基准。** 确认板版次上的 PC9/MCO2 可接探头，且这一路与板载功能无冲突。临时在验收构建的 `s01_test_run()` 前加入 `HAL_RCC_MCOConfig(RCC_MCO2, RCC_MCO2SOURCE_SYSCLK, RCC_MCODIV_15);`，由用户重建并烧录该测量版本。让核心自由运行，用示波器或频率计测 MCO2，预期约 36.6667 MHz，实测值乘 15 是 SYSCLK。PC9 无法探测时，可在经板级确认的空闲 GPIO 上用 SysTick 每次中断翻转一次，通过仪器验证约 500 Hz 的方波，再用 `2 × f_GPIO × (LOAD + 1)` 推导 CPU 时钟。测试测点和仪器误差随结果记录。

验收记录应保存板版次、硅修订、Option Bytes 前后值、供电确认依据、固件版本或 HEX 哈希、冷启动/NRST 次数、测试变量、Fault 状态和仪器读数。验收完成后，以 `S01_SELF_TEST=OFF` 重新构建日常运行固件。
