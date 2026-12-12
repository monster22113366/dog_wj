# dog_wj G2 开发报告

## 基线与整改

Dot 的 G1 CONDITIONAL PASS 审核对象是 S00 之上的完整工作区。比对了 `../dog_wj-archives/dog_wj_G1_20261208/evidence/source.{before,after}.sha256`、HEAD 及未暂存和未跟踪清单。169 个文件 SHA-256 均相符，75 个待提交文件的索引内容逐一复核通过。建立 G1 开发基线 `b7b78d58d7b7c539581454b4d39babcb4f54148a`。保留了 G1 审核归档与 `build/G1-evidence`。

| 编号 | 处理 | 复验 |
|---|---|---|
| G1-P2-01 | `capture.py` 在读到水位后的有效 System、核对 schema 和固件 CRC 后才发送 Down 0。先完成同一接收块的检查。有校验错误或超时时退出并归档。 | CRC 正确但固件身份错误、CRC 损坏、握手超时三条路径均断言零字节发送。匹配路径发送一次。 |
| G1-P2-02 | Cortex-M7 Nano `context_gcc.S` 中以 EXC_RETURN[2] 选择 MSP 或 PSP 的硬件异常帧，保存 LR 和 R4–R11，C 入口通过 MSP 向下对齐到 8 字节。保留诊断帧地址，C 返回后执行原地停机。 | 四档反汇编确认 `mrs r1,msp`、`bic #7`、`msr msp,r1` 在 BL 之前，保留唯一向量入口、PendSV 的 PSP/PRIMASK 及 D8–D15 上下文路径。异常触发待实机。 |
| G1-P2-03 | O01 使用 HAL Tick 差与 DWT 周期差交叉校验，允许约两 Tick 的量化和读数间调度偏差。遇到不合理区间时用 V1 的无效时间及质量值 6 发布，将当前两计数建立为新基准，丢开可疑增量。从下一正常间隔继续累计已接受时间。 | 主机 C 用例复现 10 ms 对应的错误 6,899,940 μs 差、正常 DWT 回绕、恢复和多圈歧义。暂停期间两个计数同步停走，或误差仍在容差内时，无法据此检测。 |
| G1-P2-04 | G1 手册和 S01 探针说明使用当前固件 ELF/MAP 的符号。 | 普通 Debug 与 Release 已观察到不同的 `_SEGGER_RTT` 地址。四档验证分别定位控制块及自测符号。 |
| G1-P3-01 | 保留 Nano 的 `thread.c:797` 未链接路径警告。 | 两种 Release 仍有该既有警告，四档 ELF 仍无 `rt_thread_control`。 |

第三方代码沿用 RT-Thread Nano 4.1.1（Apache-2.0）和 SEGGER RTT 8.58.0（库随附许可证）。Nano 的唯一源码修改为以上 HardFault 汇编。新增的 STM32 UART/LL 文件为 CubeMX 从 STM32Cube FW_H7 V1.12.1 复制的原始源码。Unitree SDK 用于主机交叉验证，保留来源和文件哈希。[G1 第三方清单](../G1/development.md) · [SDK 及板级出处](wire.md)

## 架构、线程与内存

```text
Reset / SRAM ECC → S01 MPU、Cache、时钟、DWT → CubeMX GPIO、DMA、USART2/3
  → RTT / O01 初始化 → 静态 RT-Thread 调度器及电机事件对象
  → APP 统一注册与启动 → 500 Hz 控制 / 事件驱动双总线 / O01
```

`Src/main.c` 保留 CubeMX 初始化及既有 APP 入口，S01 HAL SysTick 启动路径保持原样。单一 SysTick 中断先推进 HAL，再推进已启动的 RTOS。全部 APP 线程实表如下。

```c
THREAD(g2ctrl, app_motor_control_thread, 3072, 4, 1, DTCM)
THREAD(g2bus,  app_motor_bus_thread,     2048, 8, 1, DTCM)
#ifdef G1_SELF_TEST
THREAD(g1probe, app_probe_thread,        1024, 5, 1, DTCM)
#endif
THREAD(o01,     app_observer_thread,     2560, 20, 1, AXI)
```

- `g2ctrl` 使用 1 ms RT Tick 与 2 ms 绝对周期。快照在调度器短临界段复制，IRQ 仍可运行。随后直接执行反馈有效性、保护、目标、PD、输出发布。越过截止时跳过失效周期，保留 DWT 耗时和超期计数。控制线程无 RS485 传输等待。
- `g2bus` 是两路事务、TX/RX 缓冲、原始反馈及通信统计的所有者。IRQ 只提交状态和 RT-Thread 事件。RX/TX 以 DMA/USART 回调驱动，尚未结案时最多每 Tick 检查一次 DWT 超时。每总线一笔在途。慢设备跨越控制周期时继续推进剩余关节，下一次发送使用最新发布输出，避免拖累前序关节所属总线之外的通信。
- `o01` 按既有 100 Hz 周期生成快照，用短调度器临界段复制后在本线程编码。单生产者 Up 0 路径按帧提交，环满丢整帧。`g1probe` 的联合自测继续生效。

| 代码位置 | 内容 |
|---|---|
| `USER/BSP/rs485/`、`dog_wj.ioc`、生成的 UART/DMA/IRQ 文件 | BSP 字节事务、物理总线及中断时序 |
| `USER/Component/im6014/` | `im6014_encode/decode/crc32`，`im6014_write/read` 调用消费方定义的 begin/take |
| `USER/Component/pd/` | `pd_torque` 计算纯 PD＋前馈计算式 |
| `USER/APP/motor/motor_profile.c` | 唯一十二轴配置与待标定状态 |
| `USER/APP/motor/motor_policy.c` | 校准、坐标、目标处理、模式和安全判断。无需 HAL/RTOS，主机可直接测试 |
| `USER/APP/motor/app_motor.c` | RT 事件、发布与取样、协议与 BSP 绑定、G3/G4 输入接点 |
| `USER/Tests/g2/`、`tools/tests/g2_*` | 独立可选固件探针，主机硬件替身与协议/控制回归 |
| `tools/telemetry/telemetry_config.json`、`cmake/g2.cmake` | 新观测组、注册与构建依赖 |

`app_motor_target(mode,q,reference_age_ms,enable)` 供线程调用，Mode 1/2 接收十二轴绝对关节 rad，观测引用年龄上限 40 ms。通过验证且需裁剪的目标仍可入队，非有限输入及超龄引用拒绝入队。有效目标超过 60 ms 未更新会禁能。入队和实际使能分别通过 API 返回值与控制状态观察。`app_motor_confirm_folded()` 由调用方完成机械折叠确认后在本地发起。`app_motor_emergency(asserted)` 在 APP 初始化后可由线程或正确执行 RT 中断入出栈的 ISR 调用。断言产生优先 STOP 事件并阻止后续 FOC 发起；当前 USART 已在移位的字节和已经到达执行器的命令须按物理时序处理。

## 校准和输出保护

| 条件或输入 | 软件动作 |
|---|---|
| 默认未交付标定 | `MOTOR_INHIBITED`。RS485 线路/ID 确认后可启用 STOP-only 查询。已验证十二轴配置或受限单轴自测才具备闭环资格。 |
| 折叠确认 | 要求当前真实、健康、已停止的反馈；在配置的速度与位移窗口内达到连续稳定时长再记录每轴转子参考角。失败需要新的明确姿态确认。 |
| Mode 0、急停 | 关闭控制模式，丢弃途中的使能请求。总线主线程取消 FOC 并优先安排 STOP。区分请求停机、UART TC 已发 STOP、最新 STOP 反馈确认和断链未知。 |
| Mode 1 / Mode 2 | 首次使能须已校零、健康反馈连续稳定、已确认所有相关驱动器 STOP、当前位置在软约束内，并收到新使能请求。PD 的参考速度和前馈为零，驱动内 Kp/Kd 为零，纯转子力矩。 |
| Mode 3 | 以当前命令轨迹点进行五次平滑趋近折叠角，遵守速度、力矩和组合限位。命令及反馈均达到折叠容差后保持 PD。 |
| 异常及恢复 | 温度、电压、驱动故障和告警、速度、实际硬行程、过期或无效反馈均可触发 STOP。G2 统一采用保守故障禁能。反馈连续性失效或编码器重置事件会清除本次零位；普通停机与重新使能保留有效零位。故障解除、健康稳定、明确新使能三个条件均须满足。 |

关节变量采用转子反馈与减速比单次转换。估算关节力矩使用理想传动。每周期先将目标裁剪到单轴软限，再沿上一目标至新目标的线段应用组合包络和目标变化率。现用每腿一条经确认的髋膝线性带加独立限位表示保守凸包络，实际闭链机构必须验证该区域以及折叠到工作区的连续路径。若不能得到内含且适用的包络，须在实机配置前调整约束表达式。实际位置按独立硬限和组合硬限监测。上电校零数据只在 RAM 保存。

## O01 与离线证据

JSON 中增加 `motor_control`（25 Hz）、`motor_joints`（10 Hz）、`motor_bus`（10 Hz）。保留 System 10 Hz、G1 25 Hz 与 V1 线格式。正常配置上行约 13,765 B/s，8191 B 环满后整帧非阻塞丢弃。观测包含 G2 的真实状态与回调统计。未收反馈用 `received` 位与 `age_ms=UINT32_MAX` 表示；收到过的值为最后有效解码，须结合 `valid` 和 `calibrated` 判断。

| 构建 | Flash 链接占用 | AXI .data / .bss | DTCM .dtcm_bss / MSP 保留 | D2 .dma_buffer / .rtt_buffer |
|---|---:|---:|---:|---:|
| Debug | 71,072 B | 176 / 8,104 B | 5,328 / 1,024 B | 128 / 8,320 B |
| Release | 36,144 B | 176 / 8,104 B | 5,328 / 1,024 B | 128 / 8,320 B |
| 联合自测 Debug | 75,656 B | 264 / 8,568 B | 6,480 / 1,024 B | 160 / 8,352 B |
| 联合自测 Release | 39,176 B | 264 / 8,568 B | 6,480 / 1,024 B | 160 / 8,352 B |

Heap 保留到 AXI 末端。S01 联合自测另在 SRAM2 尾部保留探针。区域占用百分比包含这些保留空间。DMA 共有 4 个 32 B 对齐的对象，按 TX/RX、总线分隔，D2 初始化清零先于 BSP 启动，MPU 非缓存。每档 RTT 地址由各自 ELF/MAP 确认。四档均验证 H723、hard-float、GNU 栈标记、链接脚本唯一、向量表、D2 段边界和 G2 自测隔离。GCC 单函数栈帧最大值中，控制入口 664 B，总线入口 112 B，观测快照 888 B。这些数值不包含完整调用链和抢占现场。实机栈高水位与 ISR 延时仍待测量。

主机跑通过 10 项 G1 测试及 G2 BSP、协议、状态机、两路模拟事务和 O01 编解码。BSP 测试编译真实 `rs485.c`，HAL/DWT 是替身，覆盖 DMA 与物理 TC 区别、超时、迟到、错误、取消、恢复和独立运行。控制集成夹具调用正式策略、PD、协议和生成的遥测代码，双总线反馈为可控夹具，完整 RTOS 与 MCU DMA 时序留待实机。实际 CubeMX 6.14.0 在隔离副本重新生成并应用供电补丁，Debug/Release 的 Flash 二进制和 schema 与工作区各自匹配。生成日志包含可选 DMA 参数和未启用 IP 的导入诊断，核对实际生成的 UART/DMA、用户区和链接路径后完成构建。[复验命令及证据索引](README.md)
