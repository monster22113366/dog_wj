# dog_wj 平地闭链仿真

当前入口见 [G01-B-R2运行手册](docs/CLASS_CTRL/G01_B_R2/03_RUN_MANUAL.md)，五项最终整改见 [R2摘要](docs/CLASS_CTRL/G01_B_R2/00_SUMMARY.md)。

当前定向整改见 [G01-B-R1报告](docs/CLASS_CTRL/G01_B_R1/00_SUMMARY.md)。run.sh现从经过核验的独立快照构建，直接run.py会拒绝来源不匹配的程序。

在本目录执行。默认 CMake 使用本机 `~/Projects/rl-workspace/.venv/bin/python`、MuJoCo 4.0.0、GLFW、C++17 和 C11。可用环境变量 PYTHON 指定已有的同版本环境。分析使用 NumPy、Matplotlib，离屏核验还用 Pillow 和 EGL。

```bash
./run.sh config/stand.json
ctest --test-dir "$(cat build-current.txt)" --output-on-failure
./run.sh --viewer --set duration=60 --set paused=1
./run.sh --fixture config/stress.json
```

首条命令会编译 CODE 公共核心与 ESKF，执行 5 秒浮动模型联合试验，打印独立结果目录并生成 CSV、PNG 和 PDF。它从站姿附近释放。验证折叠起立用 `config/rise.json`。不带配置默认为 DISABLED，自由机身会落地。退出码 0 只表示程序完成。

- [构建、键盘、实验与记录](docs/CLASS_CTRL/manual.md)
- [架构、模型、传感器和接口](docs/CLASS_CTRL/design.md)
- [独立测试、联合结果与待验收项](docs/CLASS_CTRL/validation.md)
- [证据目录](docs/CLASS_CTRL/evidence/) 含机读数据、离屏帧和分析图表。

实机未标定。当前运动验收存在失败项，尤其是折叠起立、离地及行走。不要将仿真力矩配置下发到硬件。
