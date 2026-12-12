# G4 集中实机运行手册

## H0～H1 基板、启动及 RTT

按 G1～G3 手册确认 MC02 型号与供电、只读核对 Option Bytes、完成双总线 STOP 回读和遥控/姿态实机验证。首轮断开电机动力电源。先验证 MCU、电源和 Linux 数据链路。涉及主动输出前，固定机构并由操作者检查独立硬件急停及能量限制。

```sh
cmake --preset Release -B build/G4-Release
cmake --build build/G4-Release
arm-none-eabi-objcopy -O ihex build/G4-Release/dog_wj.elf build/G4-Release/dog_wj.hex
```

人工用 CubeProgrammer 烧录并校验当前 HEX，保留匹配的 ELF、MAP 和 schema。默认构建的电机 `profile=0`，应保持禁能。

RTT 未启动时，在断开电机动力的 H0/H1 条件下用匹配 ELF 查看 PC、LR 和调用栈。若停在 `Error_Handler`，根据反汇编中的返回位置区分 `bsp_system_early_init` 的 Option Bytes 检查与 `SystemClock_Config` 的 HAL 时钟错误。只读查看 `FLASH_OPTSR2_CUR`、`RCC_CR`、`RCC_CFGR`、`PWR_CR3` 和 `PWR_D3CR`，核对 BOOST、TCM/AXI、HSE、PLL 及 LDO/VOS。操作顺序见 [G1 手册](../G1/hardware.md)。

## H2 Linux ECM、Ping 与只读 UDP

接入 USB 后用 `lsusb`、`ip -br link` 和 `ethtool -i <接口>` 确认新网卡及 `cdc_ether`。板端实验室 VID/PID 为 `cafe:7230`。使用独立网段，避免其他接口也配置 `192.168.77.0/24`。

```sh
IF=enx0123456789ab    # 换成实际 ECM 接口
sudo ip link set "$IF" up
sudo ip address replace 192.168.77.1/24 dev "$IF"
ip route get 192.168.77.2
ping -I "$IF" -c 4 192.168.77.2
python3 -B tools/network/mcu_udp_v2.py listen --count 20
```

现场可用 NetworkManager 保存独立的 MC02-ECM 配置。选择实际 ECM 接口后创建一次。此配置不设置网关、DNS 或默认路由，USB 拔插后由 NetworkManager 自动重连。

```sh
nmcli connection add type ethernet ifname "$IF" con-name MC02-ECM \
    ipv4.method manual ipv4.addresses 192.168.77.1/24 ipv4.never-default yes \
    ipv6.method disabled connection.autoconnect yes
nmcli connection up MC02-ECM
nmcli -f GENERAL.CONNECTION,IP4.ADDRESS device show "$IF"
ip route get 192.168.77.2
```

期望收到从 `192.168.77.2:50000` 发往 `192.168.77.1:50001` 的 V2 STATE，冷启后 boot ID 非零。未绑定时 session 与 ACK 为零，默认模式 0。未标定关节或未批准 IMU 的有效位清零。用 `tcpdump -ni "$IF" 'arp or icmp or udp port 50001'` 记录实际频率与报文。老版本、错端口和脚本走错接口均应先核对。

```sh
python3 -B tools/telemetry/capture.py --elf build/G4-Release/dog_wj.elf \
    --name g4_usb_probe --probe cmsis-dap --swd-khz 4000
```

使用 J-Link 时改 `--probe jlink`。Ctrl+C 归档采集。观察 `network.csv`、`network_boot.csv`、`motor_foc_entry.csv`、`motor_trajectory.csv`、`motor_control.csv`、`motor_joints.csv` 和 `motor_calibration.csv`。RTT 的 ELF/schema 及固件必须对应。拔线或挂起后核对 disconnect 计数、最近原因和代际，重连恢复 STATE。用对应 ELF 的符号而非绝对地址定位控制块。

如果 USB 已连接但还没有 STATE，读取 `network_boot` 的 `status`、`last_error` 和 `restarts`。HSI48 首次就绪时立即初始化 RNG，之后外设复位相隔至少 20 ms。取得非零 boot ID 后才发布 STATE。

## H3～H4 线路与标定

先对照连接器和原理图核对 A/B、参考地与终端，再检查 UART 和协议。按 G2 手册做单轴 STOP 查询、空载低力矩、单总线和双总线反馈，逐项确认电机映射、方向、PD、温压、机械范围、组合约束和看门狗。全部参数由操作者在实机确认后填写，保持 G4 配置的最终审阅流程。测网络动作须满足遥控映射、姿态安装及必要姿态限值前置条件。

**每次冷启动或复位前，操作者必须先将机器狗放入规定的机械折叠姿态，并在校准完成前保持静止。** MCU 保持禁能，双路只发送 STOP。在已核准十二轴 Profile、全部可信反馈新鲜且稳定后，MCU 自动记录本次启动的零位，然后进入 `MOTOR_READY`，等待遥控许可和上位机合法请求。编码器反馈只能证明在线和稳定，真实折叠姿态由操作者保证。

在 RTT 的 `motor_calibration.csv` 核对 `online=0xfff`、`trusted=0xfff`、`calibrated=1`、`count=1` 和十二个转子零位。等待时查看 `state`、`reason`、稳定窗口和 Motor 原始反馈。校准后若零位因失联或编码器参考中断失效，先安全断开动力，恢复正确机械折叠，再按同一流程重新上电。短暂 USB 断开、会话重建和急停解除沿用本次仍可信的零位。

## H5～H6 受限联调与正式轨迹

按 [V2 规范](MCU_UDP_PROTOCOL_V2.md) 给已确认的小幅站立试验配 12 轴目标。上位控制测试进程绑定主机 50001 端口，每 20 ms 读取最新有效 STATE 并生成 TARGET。可复用 `tools/network/mcu_udp_v2.py` 的 `decode`、`encode_target` 和 `read_state`。下面是应执行的状态流。

| 步骤 | 操作和预期 |
|---|---|
| 接管 | 遥控拨 Stand。选择新的非零 session，从最新 STATE 读 boot ID 和 seq，用实际核准的 12 个终点角周期发 Mode 1 |
| FOC 进入与起立 | session/ACK 后，`mcu_mode=1` 包含零力矩进入阶段。核对 `motor_foc_entry` 状态 10、各轴发送整数力矩为 0、两路等待掩码及最新确认。全部确认后才开始轨迹。Mode 1 每次发相同终点，进入和轨迹均不重启 |
| 就绪 | 检查 `mcu_mode=2`、实际执行参考到终点、关节误差、速度及连续到位窗口 |
| 策略 | 只在就绪时拨 Policy，收到遥控模式 2 后及时发 Mode 2。首次选择已批准的小幅绝对角目标，确认实际 `mcu_mode=3` |
| 下蹲 | 拨 Passive，按 50 Hz 发 Mode 3 和零数组。核对 `mcu_mode=4`、Motion 来源姿态许可、到位和折叠保持 |
| 禁能 | 停止周期命令并在同一 socket 发当前会话的新序号 Mode 0，等待可能的最终 ACK。使用故障、STOP 回读及物理停止证据确认 |
| 故障 | 先在禁能下查网络，后在安全受限条件下逐项测试链路、背压、重放、超时、遥控急停和一路 RS485 失效。断线、租约到期及已发 STOP 的时间分别记录 |

FOC 退出后用 `motor_foc_entry.last_result` 和 `last_reason` 查最近一轮结果。结果 0 为尚无已结束尝试，1 为进入 ACTIVE，2 为 FOC 超时，3 为故障，4 为 STOP 或撤权。用 `attempts`、`timeouts` 判断是否有跳采。控制快照内的位置年龄见 `entry_position_age_ms`，缺失为 `UINT32_MAX`。判断 STATE 时还要计入快照发布后的时间。

只需从本机单独发禁能时，下列命令要求当前会话仍存在且端口可绑定。活动测试发送器通常应在自身 socket 上发 Mode 0，因为停止发送器后会话可在 60 ms 内失效。

```sh
python3 -B tools/network/mcu_udp_v2.py disable --session 0x12345678
```

如果上位机无法确认状态、ACK 未出现或反馈不可信，按现场急停流程切断动力并排查，不依赖重发恢复运动。每次恢复要重新确认健康条件、遥控、授权与全新会话。测量控制实际周期、最坏 USB/RS485/IMU 并行延迟和线程栈高水位。[实机矩阵](G4_HARDWARE_PENDING_MATRIX.md)
