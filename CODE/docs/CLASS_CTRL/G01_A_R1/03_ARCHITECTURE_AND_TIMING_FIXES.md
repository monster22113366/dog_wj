# APP 装配及时间

app_control.h 定义 control_t、control_ops_t、Manager、Runtime。私有静态实例持有指向 static const ops 的指针，自身能力为 read/step。读取接口 int app_control_read(void*,size_t) 经 Ops，空指针与非整长拒绝。依赖的 Attitude、Remote、clock 和 cycles 为 C 内私有函数指针。Control 注册不再调用 Motor。app_init 注入全部依赖，绑定 app_control_step 到 Motor，并把 app_control_read 注入 Observer。没有新线程或 io 业务对象。

时间采用一次物理同时的 RT/HAL 锚点。在极短 IRQ 保护区读取 rt_tick_get 与 HAL 时钟，扣除 RT 与 Motor sample_ms 的差得到此 Motor 拍的 HAL 时刻。后续依据 Motor 无符号 Tick 差推进该锚点，不再用稍后 HAL now 重解释持有样本。HAL 原始采样差在对应锚点上展开到 uint64 微秒。两个时钟由 SysTick 同步推进的事实仍是 MCU 前提。ISR 外进行计算，不阻塞等候同步。

重复样本保留同一采集时间，原倒退检查继续存在。Dot 原两种边界的改正断言、核心错拍/过期/换代/回绕用例均运行。初始锚定前的样本无法由有限原始计数恢复无界历史，超龄按原有效性拒绝。

单写者仍为 g2ctrl。Observer 只读复制镜像，不反写业务。快照新增算法 tick、微秒、Motor 原始 sample_ms、epoch 和阶段有效位。Motor 因硬件故障在调用 Core 前退出时，保留上一份 Control 快照及其原 tick/sample_ms，诊断者必须与 Motor 当前拍比较，不能当作本拍算法正常运行。分组输出中的 RTT 帧时刻仅表示遥测序列化时刻。
