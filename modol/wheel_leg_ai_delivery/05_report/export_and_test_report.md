# 导出与验证 | P5F_4200
在 Apple Silicon Mac（CPU）从第 4200 轮检查点的 actor 导出 ONNX。ONNX checker 完整检查通过，ONNX Runtime CPU 验证动态批次（含 N=1 和 N=1131）。
 
| 项目 | 结果 |
|---|---|
| 验证输入 | 1131 条，875 条 MuJoCo 观测 + 256 条合成输入 |
| 检查点 actor 对独立 TorchScript | 最大绝对差 0 |
| ONNX 对独立 TorchScript | 最大绝对差 2.38419e-6，逐元素 atol=rtol=1e-5 通过 |
| MuJoCo ONNX 站立 5 秒 | 无跌倒，水平位移 3.26 cm |
| 接续 +0.8 m/s 命令 2 秒 | 无跌倒，末 0.5 秒平均前向速度 0.797 m/s |
| 地形 XML | 成功加载；未重跑地形门控 |
 
MuJoCo 4.2.0 物理子步 1 ms，固定观察/执行延迟 10/8 ms。闭环是两项仿真快测，不替代历史完整门控或真机验收。完整数值及实际依赖版本见 export_metrics.json，原始验收明细另附。
 
从压缩包根目录执行：
 
```sh
python3 03_validation/generate_reference.py --check-onnx
shasum -a 256 -c 05_report/SHA256SUMS.txt
```
 
从交付的 TorchScript 复算 golden 输出并与已存参考值、ONNX 输出对照。Python 3.12、PyTorch 2.14.0（需要 TorchScript 加载）、NumPy、ONNX Runtime；只有做仿真才需要 MuJoCo。
