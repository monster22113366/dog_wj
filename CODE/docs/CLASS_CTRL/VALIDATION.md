# 构建、离线验收与运行手册

以下命令都在 CODE 运行，使用 CMake、Ninja、主机 C/C++、GNU Arm Embedded 13.2.1、Python、MuJoCo 4.0.0、NumPy 和 Matplotlib。工具不调用烧录或探头。

```sh
cmake -S USER/Component/control_core -B build/core
cmake --build build/core
ctest --test-dir build/core --output-on-failure
cmake --preset Debug && cmake --build --preset Debug
cmake --preset Release && cmake --build --preset Release
/home/monster/Projects/rl-workspace/.venv/bin/python -B tools/tests/class_ctrl.py
```

完整脚本使用相对工程位置找到原模型及参考仓库。通过 git show 提取指定对象到 build/dw/reference，不切换参考工程。build/class-check 保存每条命令的输出、ESKF 曲线、独立 C++ 消费者与严格 C11 Host 构建。提交给独立验收的快照见 [offline.json](offline.json)、[model.json](model.json)、[reference.json](reference.json)。这三个文件会随复验更新。禁止使用 Python -O 关闭断言。

## 结果与边界

本次 25 个命令阶段通过，包括配置、编译、运行和检查。没有把编译次数计为独立算法用例。

| 检查 | 已验证内容 |
| --- | --- |
| Host | 禁用 C 扩展，警告即错误，UBSan 与浮点转换检查。api、pipeline 两组 CTest。另从纯 C++ 父工程 add_subdirectory、链接并运行 |
| 模型 | seed 42，FR/RR/RL/FL，1,177 组含站姿、零角与边界。MuJoCo 原始足点中心差分步长 1e−6 rad，最大位置 6.28e−8 m、Jacobian 6.31e−8 m/rad、E 闭合 1.45e−9 m 以内。速度、虚功、IK 回代、不可达、闭链约简重力均通过 |
| 方案 A | 15 个非空接触掩码固定输入，编译原 contact_qp、foot_trajectory、adaptive_trot、vmc。QP 力/轮数/状态/gap 最大绝对差 8.18e−14 以内。含状态 2 的可行输出。自适应最大误差 1.25e−7，摆动位置与速度 2.63e−7，VMC 3.84e−6 以内 |
| 控制 | 合成站立负载、对角卸载与加载、零速度踏步、前后与双向 yaw、跨挡、跟踪到达与失败、单足滑动、全失信超时、杆臂与变 dt 惯性预测、重复时间戳、无效值、异代提交、急停重解锁、摩擦与力矩裁剪 |
| G1 / G3.1 | G1 十项通过。RTT 满缓冲、回绕、CRC/固件身份、模拟断链归档、O01 重复时钟中断和缺失 System 标记 |
| G2 | SDK 字节向量、比例与方向、整数限幅、软限外向力矩阻断、联动硬限、校零、异步超时及正常/自测两种 O01 编解码 |
| G3 / HW-R01 | BMI088、SBUS、ESKF、启动注入、遥控与姿态撤权。hw_r01_motor.c 用真实控制适配器与双路替身验证 FOC 逐轴确认、错误回复、超时、独立急停、旧代际、计算中撤权、过期发送拦截和提交/反馈分离 |

误差口径为固定输入最大绝对值。几何使用单精度，约 0.4 m 尺度 ULP 为约 3e−8 m，FK 与 Jacobian 门限 1e−7，速度/虚功考虑向量乘积放大分别用 5e−7/1e−6，重力 1e−6 N·m，IK 回代 2e−6 m。QP 在双精度下对照 CPU 的 3.17 与 4.0 数学库，四项点积归约顺序会改变活跃顶点选择，修正顺序后采用 1e−8，足以识别轮数或状态变化。其余按浮点尺度及上述实测最大差设 3e−7、3e−6、3e−5。不同体系结构须重新核对。原版 Go2 足点、仿真真值、全程轨迹不在这些容差之内。

G2 原断言把“默认硬件全部未映射”和“未获控制许可”混用。现分别验证默认单轴已映射、其余十一轴逐项未映射、常规版未许可、自测版台架许可。另建完全未映射副本保留 !mapped && !verified 和 INHIBITED 断言。重复 ID 与有效十二轴合成 Profile 分开测。原位置斜坡改由核心验证，Motor 改测真实请求、反馈、限幅及故障撤权。

## 资源与路径

字节数取本轮 ELF 的 LOAD 地址跨度、节表与 Map。SelfTest 同时打开 S01/G1/G2/G3 自测开关，仅做构建检查。

| 镜像 | Flash | AXI data | AXI bss | DTCM bss | DMA | RTT |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Debug | 161888 | 456 | 15640 | 23416 | 320 | 8320 |
| Release | 82256 | 456 | 15632 | 23416 | 320 | 8320 |
| SelfTest | 166472 | 464 | 15800 | 24568 | 352 | 8352 |
| SelfTest-Release | 85568 | 464 | 15792 | 24568 | 352 | 8352 |

链接脚本 USER/Linker/stm32h723_s01.ld 将 AXI 剩余空间划给 heap，DTCM 顶端保留 1024 B MSP，故链接器区域使用率可显示 100%。Release 最大单帧 contact_qp 3384 B，actuate 1512 B，run 1248 B。g2ctrl 栈由 3072 扩至 16384 B，仍需测完整调用链及异常入栈。verify_g1_elf.py 检查向量、浮点 ABI、启动顺序、内存边界、DMA/RTT 对齐及线程。未将静态栈帧求和当作实机高水位。

旧 build/Debug、build/Release 目录的 CMAKE_HOME_DIRECTORY 指向迁移前根目录，保留作历史。预设改用 build/class-Debug、build/class-Release，完整脚本同时给出 class-SelfTest 与 class-SelfTest-Release。每个目录有 dog_wj.elf、dog_wj.map、telemetry/schema.json 和 CMake File API codemodel。新环境第一次使用预设若需要 File API，先执行完整脚本创建查询。

- CubeMX 工程入口为 CODE/dog_wj.ioc，未启用 USB 设备 IP。静态复核移除遗留 USBFreq_Value。未运行 GUI 再生成。后续只在隔离副本生成，复核供电、IRQ、时钟、链接脚本和 O01。
- ROSys 项目根选 CODE，目标 dog_wj，保留 tools/telemetry，禁止覆盖部署。OpenOCD RTT 脚本通过匹配 ELF 的 _SEGGER_RTT 符号定位，cmsis_dap_backend usb_bulk 属于调试器。Ozone、下载工具按当前构建 ELF 选择符号和镜像，禁止沿用旧 mailbox 地址。本轮只核查路径、ELF 和模拟采集。
- 删除审计以 [removed.txt](removed.txt) 为逐文件清单。移除 BSP/usb、APP/network、Component/network、TinyUSB、lwIP、cmake/g4.cmake、主机工具、网络夹具与 ecm 线程。移除 app_init、Motor、Observer、schema 的会话、租约与网络目标依赖。保留通用启动向量弱符号、HAL/CMSIS、USART2/3、UART5、SPI2、DMA、DWT、SWD/RTT、原历史 CSV 与报告。脚本断言清单内文件消失，检查编译命令、Map、强 IRQ、ELF 符号和 schema。未改共享 PLL1/HSE 或公共复位逻辑。

## O01 与调参顺序

沿用原 100 Hz 观测线程，build/class-Release/telemetry/schema.json 的 fingerprint 为 `3fd9b78dc13f4ba6e09efa06efc0ee4e1ac4f19a71ef2d5c0bbbc81b3cce2b21`。不同构建用各自产物，禁止旧 schema 解码新日志。离线可用 `python3 -B tools/telemetry/analyze.py --help` 查看归档分析入口。capture.py 默认 ELF 指向 class-Debug，真正采集会连接探头，本轮只用 mock。

| 组 | 读法 |
| --- | --- |
| system、g1、motor_control | 先看固件身份、时间断点、丢帧、period_cycles、work_cycles、超期与最终安全原因 |
| remote、attitude | 核验原始通道、有效位、安装标志、比力、姿态与样本年龄 |
| control | 目标高度/yaw、实际 mode/stage、速度与高度参考、W 位姿平移部分、health/reason、实际 dt。cycles 按快照、FK、接触、KF、L1、L2、L3 分段，乘 1e6/core_hz 得 μs。提前退出的阶段计零 |
| feet | FR RR RL FL 各相位、三个置信度、足目标 W、频率、占空比、净空。contact_bits 的 0–2 位为 Touch/Load/Static，3–5 位为对应有效位 |
| allocation | QP 状态、轮数、gap、残差、违反量和十二轴算法请求 |
| motor_joints、motor_feedback、motor_bus、motor_calibration、motor_foc_entry | 依次核对请求、量化提交、回读代理、总线健康、零位及 FOC 确认。异步组不可直接当作同一时刻 |

控制、足和分配组各 10 Hz，适合趋势分析；500 Hz 峰值与竞态不能靠抽样排除。后续先校验方向、时间戳和姿态，再独立评估接触、漂移、可行性与过渡，最后评估速度及转向。一次只调整一类 dw_params，保留参数、固件指纹与原始数据。

SB 的 CH5 使用 700/1350 分界，连续三帧确认。SD 的 CH9 从 1360 断开动力请求，降至 1158 解除，恢复前须回 DISABLED。参考 dog_test/USER_FILE/App/app_rc.h、app_rc.c 和本机 app_remote，通道从 1 编号。CH3 线性绝对高度，353/1024/1695 映射最低/中值/最高。CH2 正向前进，CH1 取负使左转为正，两者中心死区 .12 后重标度。CH4 不使用。TROT 零速度仍踏步，退挡先收步再趴下。遥控 verified 与 IMU 安装标志仍未放行。
