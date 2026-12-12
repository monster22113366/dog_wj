# G1～G4 实机待验矩阵

所有项目待人工验收。现有证据来自交叉构建、宿主替身和离线回归。

| 阶段 | 待验 | 实机证据 |
|---|---|---|
| G1 | MC02 版次、供电/VCAP/LDO、24 MHz HSE、CPUFREQ_BOOST、TCM_AXI_SHARED | 只读核对 Option Bytes、独立测 550 MHz |
| G1 | RAM/ECC、启动、MPU、I/D Cache、DWT、HAL/RT Tick、FPU | 冷启、复位、异常、真实时基和 PSP/MSP |
| G1 | RTT/SWD/O01 | 当前 ELF 的符号、watermark、身份、满环与恢复 |
| G2 | IM6014 和双 RS485 | 型号、ID、接地、终端、DE/RE、回显、TC、真实周转、同 ID 迟到、双路隔离 |
| G2 | 机械配置与闭环 | 12 轴映射、方向、折叠零位、单轴与髋膝组合限位、PD、减速比、速度/力矩/温压 |
| G4.1 | 上电自动校零与零位生命周期 | 每次冷启或复位前放好机械折叠姿态，核对十二轴 STOP、稳定窗口、单次校准和保持禁能。验证掉线后锁定、正确折叠后重新上电及 RTT 记录 |
| G2 | 物理停止 | STOP 请求、回读、真实驱动看门狗、独立断电急停 |
| G3 | BMI088/ESKF | SPI/片选/双 DRDY、安装、真实频率和龄期、倾角、漂移与运动扰动 |
| G3 | SBUS | 接收机、PD2/反相、SB/SD/速度通道，失联、急停与恢复 |
| G4 | USB 供电、VBUS、PA11/PA12、内置 FS PHY、PLL3Q、Linux 枚举 | 冷插、热拔、重复配置、挂起和恢复 |
| G4 | Ping 和 UDP | 实际 250/50 Hz、频率、吞吐、延迟、40/60 ms 时间边界和 boot ID |
| HW-R01 | FOC 进入与启动 ID | H2 验证完全断电后新 boot ID、拔插代际不变。H5 测各轴进入时间、40 ms 候选窗口、零力矩及超时后的物理 STOP |
| G4 | 实际起立/下蹲 | 真实时长、速度与到位阈值、轴同步、折叠保持、姿态与安全 |
| G4 | 并行运行 | 实际 500 Hz 闭环、IRQ 延迟、最长临界区、USB FIFO 及动态栈高水位 |
| G4 | 网络异常与物理 STOP | 断开、挂起、背压、任一总线故障、旧会话、在途 FOC 和重新授权 |

操作顺序见 [G1 手册](../G1/hardware.md)、[G2 手册](../G2/hardware.md)、[G3 手册](../G3/hardware.md) 和 [G4 手册](G4_RUN_MANUAL.md)。
