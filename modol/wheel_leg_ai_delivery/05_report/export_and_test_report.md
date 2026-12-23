# 导出与验证报告 | C2_800（支持跳跃最终版）

在 Apple Silicon Mac（CPU）从 `ab2950_1218.C2_800.pt`（iter 800）导出 `policy.onnx`（opset 17，FP32，动态批次）。`onnx.checker.check_model(..., full_check=True)` 与 ONNX Runtime CPU（`N=1` 与 `N=1081`）全部通过。

| 验证项 | TorchScript 基准 | ONNX Runtime 实测 | 结论 |
|---|---:|---:|---|
| 验证输入总行数 | 1081（825 条 MuJoCo 闭环 + 256 条探针） | 同左 | 覆盖站立/前进/高腿/原地跳/行进跳/倒车/下蹲 |
| Checkpoint vs TorchScript 最大误差 | `0.000e+00` | — | PASS |
| ONNX vs TorchScript 最大绝对误差 | — | `2.146e-06` | PASS（`atol=rtol=1e-5`） |
| 站立 5 s 水平位移 | `4.75 cm` | `4.75 cm` | `falls=0` |
| 接续 `+0.8 m/s` 前进 2 s（末 0.5 s 均速） | `0.791 m/s` | `0.791 m/s` | PASS |
| 高腿 `0.37 m` 保持 2 s（末 0.5 s 机身高度） | `0.3269 m` | `0.3269 m` | `falls=0` |
| 原地标准跳 `0.56 m` 轮子最大离地 | `+0.158 m`（`z_max=0.526 m`） | `+0.158 m`（`z_max=0.526 m`） | `falls=0` |
| 行进跳 `vx=+0.8, 0.56 m` 轮子最大离地 | `+0.159 m` | `+0.159 m` | `falls=0` |
| 地形 XML（`wheel_leg_arena.xml`） | 成功加载（`nq=29`） | — | PASS |

## 复验命令（在交付包根目录执行）

```sh
python3 03_validation/generate_reference.py --check-onnx
shasum -a 256 -c 05_report/SHA256SUMS.txt
```
