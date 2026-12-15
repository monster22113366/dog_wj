本轮 G01-A-R1 及 G01-B 补充整改的固定交付见 [整改索引](docs/CLASS_CTRL/G01_A_R1/00_SUMMARY.md)。

# dog_wj · class_ctrl

STM32H723 下位机使用 RT-Thread，运动参考与最终输出轴力矩在同一个 500 Hz 目标周期内计算。MuJoCo 可独立编译同一份 [C11 核心](USER/Component/control_core)。保留双路 RS485、BMI088、SBUS 和 SWD/RTT O01。

**仅限离线验收。现有 Profile 只映射 FR_ROLL，整机动力未获准。** 禁止按历史文档的地址写调试邮箱。整机校零依赖正确机械折叠姿态与静止 STOP 反馈，软件无法凭在线状态确认折叠姿态。

- [交付索引与准入条件](docs/CLASS_CTRL/README.md)
- [公共接口 v1.0](docs/CLASS_CTRL/CONTRACT.md)
- [算法与参数](docs/CLASS_CTRL/DESIGN.md)
- [构建、回归、资源与观测](docs/CLASS_CTRL/VALIDATION.md)

从本目录执行 `cmake --preset Release && cmake --build --preset Release`。当前产物在 `build/class-Release`。docs 下早期里程碑及台架记录仅用于追溯。
