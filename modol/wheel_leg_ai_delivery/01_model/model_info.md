# P5F_4200 | 轮腿底盘仿真交付
- 选型：DSH 最终对比推荐的总体最佳基线。历史 MuJoCo 原版 60/70，Strict+ 63/82，均未全部通过。该检查点是 DSH 复评保留的基线，不是其后来新训的混合模型。不同电机配置和延迟下的结果不能混用。
- `policy.onnx`：仅确定性 actor（35→256→128→64→6，隐藏层 ELU），FP32，opset 17，CPU 可运行；批次维可变。无价值网络、动作采样、训练噪声、硬件接口或控制器。
- 输入 `observation`，输出 `raw_action`。输入按 02_interface 组装；输出是未裁剪的原始动作。两者不是传感器原始包或电机电流命令。
- `reference_actor.torchscript.pt`：对应原始 actor，用于独立复算黄金输出。原始训练断点（含优化器）按可选项不随包提供；TorchScript 并非训练断点。校验见 05_report/SHA256SUMS.txt。
- 仅轮腿底盘离线推理与仿真对照，不用于实机直接运行。
