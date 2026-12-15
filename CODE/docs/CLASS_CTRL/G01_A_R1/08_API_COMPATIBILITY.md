# 接口兼容

保留 ctrl_init、ctrl_reset、ctrl_step、ctrl_get_diag 函数签名、dw_control_core 静态target、静态上下文用法、三模式、FR/RR/RL/FL、roll/hip/knee_motor、SI、B/H/W和wxyz方向。增加 dw_control_q 及参数/诊断/运行上下文字段。源码级调用可保持，双方必须重新编译，不保证旧二进制布局。使用 dw_default_params 后按字段修改的 B 调用方无需改变。自行从零构造 dw_params 的调用方须填入新增首矩、分支和过渡参数，推荐复制默认值后覆盖。

默认策略启用原选定 explore，运动响应会改变；legacy固定向量可显式关闭scheme_a_explore。dw_fk保留数学域，dw_ik改为返回可控制分支候选，B 若需要纯几何反演其他分支须另作诊断，不能把其结果用于执行。未修改mujoco_sim。O01必须切换到本次schema。APP内部read签名和Observer装配变化由CODE自测覆盖，与B公共API分开。
