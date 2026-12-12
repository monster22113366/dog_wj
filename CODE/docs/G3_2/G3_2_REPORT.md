# G3.2 主机时间连续性整改

Dot 在 G3.1 独立复验中关闭了电机安全与 BMI088 两项问题。余下 G3-P2-02 涉及 O01 报表。在真实 schema 的独立合成采集中，删除唯一标记 DWT 断点的 System 帧（序号 2，213 B）后，帧 CRC 仍全部有效，System 只剩序号 0、3。G3.1 跨压缩时间输出 3.4483 Hz。

G3.2 将可见的 System 序号缺口作为时基不确定区间。只有收到状态 6 或无效时间戳才报告已观察断点。上次确认的 System 到恢复边界间的记录保存在 CSV，跨该区间的全程频率为 `null`。两侧的连续段仍独立统计。带有效时间戳的 System 可作为新的统计起点。普通观测组序号缺口和 System 正常 32 位回绕沿用原统计行为。

定向验证包含有明确断点、丢失唯一质量标记、无实际断点但有 System 缺帧、正常回绕及普通组丢帧。两份 Dot 原始采集的帧、schema 和八组 CSV 各自逐字节一致。249 项审核快照中只有 `tools/telemetry/analyze.py` 和 `tools/tests/g3_1_o01_time.py` 改动，新增本报告。MCU 生产文件、安全配置及 schema 声明逐项匹配审核指纹。

## 验收和复验

- `python3 -B tools/tests/g3_1_o01_time.py` 运行独立构造的 V1 帧。附加 `--dot-capture` 和 `--dot-missing-marker` 分别指向 Dot 的原始和缺标记采集目录。
- `python3 -B tools/tests/test_g1.py` 验证 O01 生成、RTT、身份、归档和断连。G2/G3 主机套件复跑覆盖编码、解码、采样时基及安全路径。
- `build/G3_2-evidence/` 保存定向日志、指纹、补丁及冻结标识。G2 基线为 `18b93c295c0b35def50f2c4b068405fe5de7e2da`。

## 既有独立结论

| 批次 | Dot 结论 |
|---|---|
| G1 | CONDITIONAL PASS，四项 P2 和一项非阻断 P3 |
| G2 | CONDITIONAL PASS，五项新增 P2、一项继承 P2，保留继承 P3 |
| G3 | FAIL，历史六项 P2 均关闭，新增一项 P1、两项 P2 |
| G3.1 | CONDITIONAL PASS，P1 和 BMI088 P2 已关闭，O01 同一 P2 余下唯一标记丢失场景 |
| G3.2 | Codex Gate G3 通过，待 Dot 在联合审核中复验 |

G3.2 是后续重构的独立开发基线。既有实机待验条件仍按 G3 手册及 Dot 矩阵执行。
