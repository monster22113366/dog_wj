# dog_wj

面向 STM32H723 的十二轴控制固件，包含双路 RS485、BMI088、SBUS、USB CDC ECM、UDP V2 和 RTT 遥测。

**每次为上电校零而冷启或复位前，必须由操作者把机器狗放入正确的机械折叠姿态，并保持静止直到校准完成。** 已核准的十二轴配置会在禁能状态下等待完整、新鲜且连续稳定的 STOP 反馈，然后自动记录本次启动的机械零位。在线和稳定不能证明机械姿态正确。校准成功后驱动继续保持禁能，合法遥控许可及主机请求才能进入控制。零位失去可信度时，先恢复机械折叠姿态再重新启动。默认 Profile 尚未核准，供固件及链路调试。

- [集中实机运行手册](docs/G4/G4_RUN_MANUAL.md)
- [实机待验矩阵](docs/G4/G4_HARDWARE_PENDING_MATRIX.md)
- [UDP V2 协议](docs/G4/MCU_UDP_PROTOCOL_V2.md)
- [G4.1 定向整改与复验索引](docs/G4_1/G4_1_DOT_REVIEW_INDEX.md)
