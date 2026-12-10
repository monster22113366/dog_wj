# Gate G4 离线测试报告

**离线结果 PASS。** 执行器反馈、USB 控制器和板级信号的宿主测试使用替身。真实电气时序、500 Hz 最坏抖动和实际动作待实机。

| 测试 | 结果 |
|---|---|
| V2 C 编解码与 Python CLI | 169/76 B、所有黄金偏移、64 位时基、165 非对齐 float32 与标准库参考报文匹配。拒绝错误版本、长度、模式、保留字节、NaN/Inf 和无效 ID |
| Motor 与 Network 业务 | 六种实际协议模式、序号/RT Tick 回绕、40/60 ms 边界、Stand→Policy、拒绝无姿态策略、重复目标不重启、耦合目标拒绝、限速滞后、到位及超时 |
| STOP 安全 | 挂起、alt 失效、拔出和 reset，DMA 提交前竞争、已经在途、下蹲与折叠保持、单路锁定、健康路实际 IM6014 STOP、连续无效包、背压和退休会话 |
| USB BSP 与 lwIP | 生产 BSP 的 DCD 替身确认 PLL3Q、AF10、RNG、挂起和代际回调。有向量的生产 lwIP 验证 ARP、ICMP Echo、UDP、有界 RX、断链清队列及背压不提交旧 STATE |
| G1～G3 | G1 10 项含 RTT/身份、静态注册 5～7 线程及失败关闭。G2/G3 主机和 UBSan/浮点转换检查通过，ESKF 原合成输入测试通过 |
| Dot 八组 | 安全、反馈快照、BMI088、RS485、实链集成、SBUS 六组原断言和日志逐字节匹配。DWT/Observer 比对旧组字段、计数、时戳和序号，忽略本版新增组计数及新的 schema 身份 |
| G3.2 | Dot 原始与缺质量标记采集通过。原始帧、schema 和 CSV 逐字节匹配。跨断点或 System 缺失时不计算全段频率 |

轨迹 CSV 和 PNG 使用生产插值、限速及到位状态。反馈来自合成夹具，夹具起立/下蹲分别配置 200/260 ms。图示 FR roll，覆盖非零初速度转下蹲及 STOP epoch。它反映指令连续性测试，物理性能须由实机测量。

## 构建和资源

| 构建 | Flash bin B | AXI data / bss B | DTCM BSS B | D2 DMA / RTT B |
|---|---:|---:|---:|---:|
| Debug | 172472 | 504 / 41376 | 10040 | 320 / 8320 |
| Release | 86456 | 496 / 41352 | 10040 | 320 / 8320 |
| OnlySelfTest | 172944 | 504 / 41384 | 10040 | 320 / 8320 |
| SelfTest | 176456 | 512 / 41536 | 11192 | 352 / 8352 |
| SelfTest-Release | 88824 | 504 / 41512 | 11192 | 352 / 8352 |

ARM 验证脚本核对 Cortex-M7 Thumb hard-float、单链接脚本、AXI/DTCM/ITCM/D2 分区、32 B 对齐、RTT ABI、静态线程栈、唯一异常入口及 G4 OTG_HS 向量。组合自测包含 S01 RAM 探针，D2 几乎占满。生产包保持 8640 B D2 占用。USB 缓冲在 AXI，DWC2 使用芯片 FIFO。Debug 的 Network step 静态栈帧 1656 B，Motor read 1304 B，二者直接嵌套基数 2960 B。通过在退出 UDP 接收栈后复用快照，accept 的静态栈帧降至 216 B。线程配置 4096 B，动态高水位须上板确认。

干净 Release 构建复现 RT-Thread Nano 原 `rt_thread_control` 的 `rt_err` 未初始化警告。实际 ELF 未链接此函数，G4 自研代码未出现新增编译警告。

## CubeMX 6.14.0

在隔离副本完成再生、恢复既有供电补丁、重新构建 Debug 与 Release。分别与工作区的 HEX、Flash bin、O01 schema 和生成 C 源码逐字节一致。核对主程序、GPIO、DMA、SPI、USART、IRQ、BSP 和链接脚本。保留 CubeMX 对既有 DMA 可选参数、未配置 USB 的频率元数据及 MEMORYMAP 的诊断。USB PLL3Q 由手写 BSP 设为 48 MHz。

可复现命令、源码指纹、测试日志、ELF/MAP、构建产物和原始测试曲线位于 [Dot 复验索引](G4_DOT_REVIEW_INDEX.md) 所列归档。
