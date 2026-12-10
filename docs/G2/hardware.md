# G2 集中人工实机验收

G2 离线验收使用真实 ARM 构建和主机夹具。以下步骤供用户在 G1～G4 的计划批次中执行并记录。

## 上电前

1. 分离电机动力电源。按 G1/S01 操作检查 MC02 板版、LDO/VCAP、24 MHz HSE、芯片型号和探头参考地。CubeProgrammer 先只读导出 Option Bytes，核对 `CPUFREQ_BOOST=1`、`TCM_AXI_SHARED=00`。如与预期不符，按 S01 手册完成授权后的手工设置和重新上电复查。板级时钟验收分别记录寄存器推导、SystemCoreClock 软件值及独立时间基准测量。[G1 实机手册](../G1/hardware.md) · [S01 供电、读写 Option Bytes 和测频步骤](../../USER/S01-hardware.md)
2. 逐一登记十二电机铭牌 N6014B-12.6、固件版本、可用速率和 ID。核对 A/B 极性、两端终端实装、共模范围、地回路和动力电源额定；仅有 A/B 的连接器需要按实际设计另行确认信号参考地。确认实际 P4/P5 与 USART 的关系。MC02 供电和电机母线电压独立按各自规格处理。[MC02 与 IM6014 依据](wire.md)
3. 固定轴系和机身，建立可断开动力电源的独立急停，隔离人员。先断开人体可接触的传动与负载，设置电源的电压、电流和能量限制。固件 STOP 请求和通讯反馈用于验证，另行验证独立硬件急停。

## 构建、烧录与初始验证

```sh
cmake --preset Debug -B build/G2-SelfTest \
  -DS01_SELF_TEST=ON -DG1_SELF_TEST=ON -DG2_SELF_TEST=ON
cmake --build build/G2-SelfTest
arm-none-eabi-objcopy -O ihex build/G2-SelfTest/dog_wj.elf build/G2-SelfTest/dog_wj.hex
arm-none-eabi-nm -S -n build/G2-SelfTest/dog_wj.elf | \
  rg '_SEGGER_RTT|_ac(Up|Down)Buffer|s01_result|g2_probe|buffers|g2(ctrl|bus)_stack'
```

通过 CubeProgrammer 手动烧录并校验 HEX。Ozone 和 OpenOCD 轮流连接同一个已核对镜像，分别加载当前 ELF 和 schema。源代码、ELF、MAP、schema 与烧录文件一同归档。复位后先按 G1 验收 S01 RAM/ECC/MPU/Cache、FPU 切换、HAL/RT Tick、DWT 和 Fault 标志。G2 ELF 中 `g2_probe.protocol_pass=1` 表示固件内协议向量检查已执行。默认 profile=0，两个总线事务数为零，两个驱动线程和 O01 可独立检查。

在 MCU 自由运行且探头独占时采集。

```sh
python3 -B tools/telemetry/capture.py --elf build/G2-SelfTest/dog_wj.elf \
  --name g2_stop_only --probe cmsis-dap --swd-khz 4000
```

J-Link 改用 `--probe jlink`。Ctrl+C 后检查 `metadata.json` 的 firmware/schema 匹配、保留 raw.bin 与三个 motor CSV。基于 `motor_control.state` 读出 0 禁止、1 等反馈、2 等折叠、3 校准、4 就绪、5 闭环、6 下蹲、7 折叠保持、8 故障、9 急停。Status 必须和时间、有效掩码一起记录。可独立运行 `python3 -B tools/telemetry/analyze.py build/captures/<实验目录>`。O01 下行仅在 G1 自测时用于链路探针。

## 实机递增次序

| 阶段 | 操作 | 放行与记录 |
|---|---|---|
| 单电机 STOP 查询 | 在 `app_motor.c` 的 `motor_config`（G3.2 基线位于 `motor_profile.c`） 确认实际端口与非广播 ID，其他轴仍为未映射。确认线路适用后设 `rs485_verified=true`，保留 `control_verified=false`。先连接一个不带负载的电机。 | profile=1。只发对应 ID 的 STOP，请求 CRC 对、RX 反馈 CRC/ID 匹配，反馈模式为 STOP。观察 `stop_sent` 与 `stop_confirmed`，记录 TC、DE、首返回位和全帧间隔。 |
| 编码器及方向 | 在 STOP 确认且实验夹具安全后，用已知方向和角度的外部参考移动轴，并连续采集。 | 对比原始转子角/速度方向、38/3、独立机械量、正负温度/电压、重复上电和多圈边界。明确机械安装方向和折叠参考。 |
| 单电机低力矩 | 在独立空载夹具设 `bench_only=true`、正确 `bench_joint`、已核对的温压和软硬行程、低增益、速度、斜率及力矩，再设 `control_verified=true`。只映射此单轴，使用 `G2_SELF_TEST=ON` 镜像。 | 上电仍停机。显式确认夹具零位，等待稳定校准，再由用户发起一个受限脉冲。核对转子力矩符号、限幅、电机 FOC 反馈和目标超时后 STOP。 |
| 异常、STOP 和恢复 | 单轴固定，按已审核方案分别查超时、急停、丢帧以及无法确认停止。模拟异常可先断开命令更新。通讯断链实验须准备独立动力切断，并留意电机固件超时。 | 验证处于 FAULT/ESTOP 的时期没有新 FOC 发出。观察 STOP 已发/已确认是否一致。反馈断续后不重放旧目标，必要时重新校准，稳定后再显式使能。 |
| 同总线多电机 | 回到 STOP-only 配置，逐台加入确认过的实际 ID。测试最慢响应、坏帧、短开路及重复请求。 | 核对对应 ID、迟到隔离及下一笔恢复。负载前确认最大响应时间和守护窗，避免在通信错误期间误采样旧响应。 |
| 双总线十二电机 | 仍在 STOP-only，验证十二轴映射，记录实际总线分组与各轴最长成功反馈间隔。 | 双总线各自主推进，O01 的 12 位有效掩码、龄期、错误计数和连续采集齐全。按实际台数重算 2 ms 预算。 |
| 组合行程及十二轴受限验证 | 使用机械量具、实物折叠夹具、CAD 和组合姿态核对每腿安全包络与折叠到工作域连续路径。确认全部轴真实参数并退出 `bench_only`，让操作者在防护条件下发起验证。 | 从小幅目标开始，记录单轴/组合裁剪、斜率与实际位置保护、Mode 3 安全折叠与保持。使用后续经过验证的本地或上位机控制入口进行持续目标测试。 |
| 性能与栈 | 运行一段时间记录 `period_cycles`、`work_cycles`、`skipped`、总线最大处理用时和独立测得的线路时间。Ozone 读 RT 线程高水位及 PSP/MSP；复位、冷启动重复。 | 550 MHz 下 2 ms 约 1,100,000 周期。用逻辑分析仪核对真实时序，记录 Debug 与 Release 的最坏值、供电、探头设置和故障寄存器。 |

`app_motor.c` 的 `motor_config`（G3.2 基线位于 `motor_profile.c`） 的有源配置需要人工填写完整实测值。检查单轴方向时对照物理正方向和实际反馈，使用转子减速换算一次。正式十二轴保留 `FR/RR/RL/FL × roll/hip/knee_motor` 顺序。调试器暂停 MCU 可能会中止实时控制，涉及运动的验收使用独立急停，避免在电机输出期间用断点检查时序。

### 自测操作

`g2_probe` 的字段位于 DTCM，使用当前自测 ELF 的符号定位。观察值安全时，由操作者写 `operation` 与需要的 `q[12]`，最后写未处理的非零 `commit`。先等 `handled == commit` 再提交下一笔。每次复位邮箱清零。

| operation | 含义 |
|---:|---|
| 1 | 请求 STOP |
| 2 | 单轴自测台架确认机械夹具零位，开始条件式校准。十二轴按 G4 手册上电自动校准 |
| 3 | 发起一次 Mode 1 显式使能和绝对角目标。超过 60 ms 无新有效目标后禁能 |
| 4 | 断言急停 |
| 5 | 解除急停输入。仍须健康稳定且收到新使能 |
| 6 | 十二轴在已使能条件下发起正常下蹲。单轴夹具禁用此操作 |

`accepted` 表示邮箱操作已被接收。真实使能、校准成功与物理停止由状态、回读和独立观测共同判断。运行模式 0 在 STOP-only 与未配置固件中可用；正常构建没有这组邮箱符号。

### 诊断与恢复

- 双路都无反馈时，先检查 profile、板端接地、供电和接线，然后核对 D2PCLK1 137.5 MHz、BRR 23、DE、RX、DMA1 clock 和四个流。只前进到 TX DMA 中断而无 USART TC 时，查 NVIC、USART 标志及 DE 逻辑。
- 一路错误或迟到时，对比实际 DE/RX 窗口、帧头、波特率、终端、偏置、回波和 ID。超过 240 μs 的帧会被拒绝。发生锁住 DMA 缓冲的异常时先安全断电，确认错误原因后冷启动。
- 百分比持续丢帧时，对比真实采集速率和约 13.8 kB/s 上行预算；暂停 O01 或断探头后预期丢帧计数上升，控制及 STOP-only 通讯仍应运行。重连时开启新采集会话，核对实际固件 ELF/schema。下行测试若因帧损坏或水位超时被拒，修正连接状态后新建会话。
- 校准失败时检查实际折叠、所有相关反馈的 STOP/健康/年龄、稳定速度、折叠位移窗和温压；通讯中断或编码器重置导致旧零位失效后，恢复规定机械折叠姿态，再重新启动。
- 区分已通过的离线 CRC、DMA 状态机和构建与待测的实板 DE/回波、收发周转、吞吐、物理停止、母线断电、电机看门狗、关节限位、对称方向、校准稳定性和栈余量。状态未知时按未确认停止处理。
