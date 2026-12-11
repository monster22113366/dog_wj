# HW-R01.1 离线测试报告

## Dot 原始刺激对照

| 用例 | 整改前 | 整改后 |
|---|---|---|
| 116/122/123 ms 真实 UDP STATE 与 Mode 1 | 6/7 ms 都报掩码 `0xfff`、最大年龄 3000 μs，第二包 ACK 为 2 | 6 ms 报 6000 μs、掩码 `0xfff`。7 ms 报 `UINT32_MAX`、掩码 0，ACK 仍为 1，两层控制租约保持原时间 |
| HSI48 四次失锁/恢复，跨度 8 ms | 四次外设复位 | 零次外设复位。复位后 19 ms 仍等待，20 ms 恢复复位，21 ms 合格非零值可用。复验 DR 后当前和历史错误分类 |
| 两次 25 Hz 采样之间发生 FOC 超时 | 无丢包也只能看到 `elapsed_ms=40`、`reason=0` | 生产采集和 Host schema 解码读出 `last_result=2`、`last_reason=0x4000`。第五次尝试累计两次超时，另一次在 sink 丢帧后仍可见 |

生产 Motor/Network 主机夹具额外验证了 5/6/7 ms、单轴和全轴陈旧、缺失反馈、旧年龄残留、STOP 后再次进入、RT Tick 回绕、旧引用和当前反馈的双重拒绝及租约时间。退出诊断覆盖 ACTIVE、超时、通信/设备故障、USB 撤权、急停、遥控撤权及普通 STOP 后保持。真实 Motor→IM6014→RS485→HAL 替身验证了过渡线包整数力矩全零、双路确认和 STOP。40 ms 期限专项在 39 ms 允许零力矩 FOC，在 40/41 ms 拦截实际模拟 DMA 提交并随后发双路 STOP。

RNG 使用独立寄存器替身。另验证了无 ID 拒绝主动 TARGET、USB/Motor 继续运行、重连保留 ID、新会话合法接管、退休会话拒绝及 128 会话边界。实际 H723 时钟和随机源留待 H1/H2。

## 回归与工程结果

- G1～G4 和 G4.1 主机回归、相关 UBSan、ESKF、G3.2 原始采集及八组 Dot 历史夹具均通过。历史十二项缺陷未在原场景复现。保留历史夹具的安全断言与原有 STOP 字节核对。
- 五档 ARM 和 ELF/MAP 检查通过。Flash 二进制为 Debug 176392 B、Release 88888 B、OnlySelfTest 176808 B、SelfTest 180392 B、SelfTest-Release 91272 B。
- CubeMX 6.14.0 隔离重生成并重建 Debug、Release。两档对应的 HEX、Flash 二进制、O01 schema、生成 C/H 逐字节一致。核对 STM32 外设生成源码、链接脚本、USB 接合及真实中断向量。保留 RT-Thread `thread.c:797` 的既有 Release 警告，本轮未发现新增警告。

完整命令、原始流、schema、线包、ELF/MAP、日志与 SHA-256 清单见 [Dot 复验索引](HW_R01_1_DOT_REVIEW_INDEX.md)。
