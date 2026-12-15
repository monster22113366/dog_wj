# 三项定向整改

## R1-PORT-FEEDBACK

根因是 bridge.c 的 snapshot 从 scheme_state 恢复 GaitRuntime 后，用 max 聚合当前关节转速和滑动量，却未清除上次 feedback。一次峰值变为所有后续拍的“当前”观测，触发持续风险回退。修改为恢复运行历史后将 ControlFeedback 清零，再从当前流水线构造完整 feedback；不清除 Explorer、周期历史或自适应状态。

本拍 dq 和估计足端速度用于瞬时 rate/slip，单位 rad/s、m/s。来源是已通过控制核心时间及有效性检查的输入与本拍估计，均非接触真值。上一完成拍的 wrench/力矩占用/IK 结果属于一个控制周期延迟的分配反馈，feedback.time 按 now−dt 表达；原方案 motion_risk 的不超出两周期有效窗口保持不变。该内部结构不是可长期缓存的传感器样本，适配器不得把过期输入重新打成新时间。无效/陈旧 joint 在进入 bridge 前由核心拒绝，原反馈缺失预测与健康预算保持不变。

当前风险为本拍观测；历史峰值、风险持续秒数、周期原因和已验证速度能力仍由原策略持有。保留 exploration.c 的60ms持续风险判据、0.8s cooldown及健康完整周期后的探测恢复。短脉冲仍会进入周期证据，持续危险仍压低能力，恢复不是强行立即清空所有策略历史。选定路径仍为 features=31、explore=1、policy_v2=1、adaptive_commit，锁定参考提交 `65859eba93bc6dfc758f379b8981bb044415b166` 的策略源码本轮未改。

| 6000拍测试 | 单拍滑移/转速 | 持续前1000拍 | 持续全程 | 两次风险再恢复 |
| --- | --- | --- | --- | --- |
| 最低/最终速度上限 m/s | .30/.30 | .16/.30 | .16/.16 | .2068/.30 |

无风险为 .30/.30。两种风险各五种场景通过生产 scheme_speed/commit 路径。另将反馈设为无效或过期并注入NaN，验证接触负载不可用、不产生承重代理且不会继承旧滑移/转速峰值；持续反馈丢失的降级及失能预算由原pipeline回归覆盖。独审原始 gait/independent.csv、counterfactual.csv 及源程序保留于 evidence/dot/gait，修改前数据见 before-gait.csv。修复后原夹具和正确断言版分别运行；原程序退出正常本身没有被解释成通过。

## R1-GATHER-DWELL

根因是上一轮 WALK 恢复留下 recover_s=.2，新降级恰在摆动中进入 GATHER，空中未执行重计时，到着地下一拍即使用旧 .2s。所有进入点统一调用 enter_gather，只有跨入新 episode 时清零。已有 .2s连续稳定判据不变，必须本轮真正满足四足 Load/Static、guard、低机身速度/角速度及非降级条件。摆动未结束、参考未刹停、稳定条件中断均清零；离开 GATHER 也清零。

不累计分散的稳定片段。保留单次自动重试和模式退出规则，未增加用户模式或第二套状态机。原夹具修复后第945拍新 GATHER 为0，第1004拍着地为0，第1104拍才允许恢复。新增三轮测试每轮75拍稳定后失信，再99拍仍不能恢复，第100拍恢复，即在2ms周期下重新满足200ms。STAND退出、持续阻塞、有限重试及急停由新增和既有 R1/安全回归覆盖。

## R1-DIAG-OFF

根因是 ctrl_step 的两条 OFF 路径直接 ctrl_reset，把已经写入的本拍身份清零。新增 reset_off，仅在内部重置后恢复输入的 tick/now_us/epoch，不恢复历史算法输出。覆盖重复 DISABLED 和 LOWER完成转OFF。外部 ctrl_init/ctrl_reset 无当前输入，诊断身份仍清零。

OFF 的 valid_stages=0、observations=0；诊断身份是当前调用身份，不意味着执行了 FK/KF/L3。FAULT早退只允许读取本拍有效阶段及本拍原因，不得把保留数值当新测量。正常、急停、故障撤权、重复OFF、重新授权和LOWER完成均有断言。实际 O01 C编码61帧通过解码和schema校验，含正常阶段mask126、急停和OFF mask0。

生产修改定位：scheme_a/bridge.c::snapshot；plan.c::enter_gather/plan；control.c::reset_off/ctrl_step；dw_ctrl.h::DW_DIAG_REV。未修改默认增益、机械参数、倾角保护、关节域或硬边界。
