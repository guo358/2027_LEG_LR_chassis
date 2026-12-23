# C2_800 | 支持跳跃与高腿伸展的轮腿底盘策略交付

- **选型**：Stage C2 第 800 轮（`ab2950_1218.C2_800`），当前最佳支持**真实纯电机跳跃 + `0.20~0.37 m` 连续腿高调节**的帕累托最优基线。
- **历史完整门控**：原版 MuJoCo 70 项 **`60/70`**（`G0_JIT PASS`、`LOG_HEALTH PASS`），Strict+ 82 项 **`60/82`**（`DT_5_2_1` 3/3 全通、`ARENA_BRIDGE PASS`）。
- **跳跃能力实测**：原地标准跳（`0.56 m`）轮子最大离地 **`+0.158 m`**（机身最高 `0.526 m`，`falls=0`）；行进跳（`vx=+0.8 m/s, 0.56 m`）轮子最大离地 **`+0.159 m`**（`falls=0`）。
- **`policy.onnx`**：仅确定性 actor（`35 → 256 → 128 → 64 → 6`，隐藏层 `ELU`），FP32，opset 17，动态批次 `[batch, 35] -> [batch, 6]`，CPU/X-CUBE-AI 可直接转换。
- **`reference_actor.torchscript.pt`**：原始 TorchScript 独立推理模型，用于复算黄金输出并与 ONNX 对照。
- **`checkpoint_C2_800.pt`**：原始 RSL-RL PPO 训练检查点（含优化器与权重），用于后续续训或复查。
