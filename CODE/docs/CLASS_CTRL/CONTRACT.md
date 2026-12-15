G02 Batch01 A-R1 保留 DW_DIAG_REV=3。关节状态年龄上限 2000 μs，Static 来源位 16 表示锚点证据不确定。请全量重编 Core 和 ESKF，详见 [本轮接入契约](G02_BATCH01_A_R1/06_AB_COORDINATION.md)。

G02 Batch 01 发布 `DW_DIAG_REV=3`。静态上下文增加224 B，请用当前头文件全量重编。Static 来源位8表示主动速度证据不确定，恢复位仅表示临时速度候选。详见 [G02 A/B 协调契约](G02_BATCH01_A/08_A_B_COORDINATION.md)。

历史 G01-A-R2 的诊断语义修订为 `DW_DIAG_REV=2`，OFF 保留当前调用身份、阶段有效位仍为零。函数及布局不变，双方重新编译；详见 [R2 接入契约](G01_A_R2/05_SIMULATION_ITERATION_READINESS.md) 与 [折叠校零契约](G01_A_R2/03_ZERO_CALIBRATION_CONTRACT.md)。

本次 G01-A-R1 的修订及最新证据见 [整改交付](G01_A_R1/00_SUMMARY.md)。原始开发记录保留，起立、分支、探索策略和资源数据以整改报告为准。

# 公共控制接口 v1.0
add_subdirectory(<CODE>/USER/Component/control_core dw_build)，链接 dw_control_core，包含 dw_ctrl.h。C11 源码契约，双方重编译，禁止结构体线传。静态 dw_context，每实例单写者，字段内部使用。ctrl_init(&ctx,&dw_default_params) 绑定长期只读参数，ctrl_reset 清历史与 epoch，ctrl_step(&ctx,&input,&output) 每拍一次，ctrl_get_diag 返回借用指针，下一拍前复制。初始化和停机后先送有效 DISABLED，随后切挡并提供许可。活动中换 epoch 必须重新解锁。

顺序 FR RR RL FL，腿内 roll hip knee_motor，模型输出轴，SI。B 为 base_link，W 为启动世界，H 随 yaw，右手前左上。q_WB 为 wxyz 主动 B→W，omega_B 和 specific_force_B 由适配器对齐机身轴，平放静止比力 +9.81Z。速度沿 H.x，正 yaw 左转，高度为 B 原点距局部支撑面。足点取 foot 刚体原点。J 行 xyz 列主动轴。反力为地面对足，wrench 为世界力再力矩。

tick 与 now_us 单调递增，平台展开回绕，首拍 dt_us=2000，之后填实际间隔，积分按实际秒，跳过丢拍。所有 tag 为同钟采样 μs，valid=false 表示不可用，零值可有效。joint 每轴覆盖 q/dq，feedback 对应反馈力矩，submitted 对应上次提交并带原 epoch，tau_joint 仅算法请求。permitted 为本拍许可，request_stop 优先于 torque_valid。诊断 sources 按位，phase 按腿。不得注入真值。默认参数仅供模型联调，未获硬件授权。

## 接入示例

```cmake
add_subdirectory("${DOG_WJ_CODE}/USER/Component/control_core" dw_build)
target_link_libraries(sim PRIVATE dw_control_core)
```

```c
#include "dw_ctrl.h"
static dw_context core;
bool setup(void) { return ctrl_init(&core, &dw_default_params); }
bool compute(const dw_input *sample, dw_output *result) {
    ctrl_step(&core, sample, result);
    return sample->permitted && result->torque_valid && !result->request_stop &&
           result->epoch == sample->epoch && result->tick == sample->tick;
}
```

调用方必须检查 setup 成功，且在执行边界重新检查最新许可与 epoch。一次调用内所有指针非空、互不覆盖；参数需在实例使用期间保持不变。ctrl_reset 保留参数绑定与可选 profile 钩子。profile(1…6) 在 FK、接触、KF、L1、L2、L3 完成时触发，提前返回时未运行的阶段无回调。API_READY 表示源码接口可用。

| 字段 | 语义 |
| --- | --- |
| command | DW_DISABLED=0，DW_STAND=1，DW_TROT=2。绝对 vx、height、yaw_rate 使用 m/s、m、rad/s。estop 独立且优先 |
| attitude / gyro / accel | 时间戳分别对应姿态、去偏角速度和比力，均需有效。四元数单位长度，静止加速度包含重力支撑比力 |
| joint / feedback | 角度 rad，速度 rad/s，反馈 N·m。反馈缺失可短时预测，关节位置速度无效立即拒绝 |
| submitted | 上一轮各轴最后被 DMA 接受的量化等效输出轴力矩，整组采用最老采样时刻，跨代或缺轴置无效。不得填入 tau_feedback |
| epoch | 由执行器所有者维护。新代际先送 DISABLED。急停、关键故障后保持开关在原运动挡不会恢复 |
| foot | touch、load、stationary 各有 tag、value、confidence 与来源位。无效不得当作数值零测量。normal_N 为估算代理 |
| diag | stage 是过渡，phase 是单足状态，weight 是分配上限权重。qp_status=0 未调用，1 收敛，2 迭代上限可行，负值失败。reason 取头文件位掩码 |

时钟使用同一单调起点，tick 可跳号，活动时 now_us 差值必须等于 dt_us。命令与关节输入使用新鲜的最新值，重复足观测不再收缩 KF 协方差。错拍以实际间隔预测，超出可用时域请求停机。关节与足端变换接口遇到越界、不可达返回 false，调用方不得读取失败输出。dw_ik 的 seed 仅用于选择近邻解。
