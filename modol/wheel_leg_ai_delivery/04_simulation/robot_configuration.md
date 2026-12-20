# 机器人与仿真资产
10 kg 轮腿底盘，左右各为闭链轮腿，4 个腿关节、2 个轮。复现器把底盘质量和惯量调整到 10 kg 总质量，名义轮半径 0.0635 m。参考模型为无辅助弹簧版本。执行器仿真对应四个 DM8009P 与两个 M3508+C620；齿轮比按源仿真假设 268/17，包络是仿真模型，不等于实测标定。
 
| 策略顺序 | MuJoCo 观测关节 |
|---|---|
| 左前 / 左后 | `left_crank_joint` / `left_thigh_joint` |
| 右前 / 右后 | `right_crank_joint` / `right_thigh_joint` |
| 左轮 / 右轮 | `left_wheel_joint` / `right_wheel_joint` |

`simulation_assets/` 提供平地和地形场景、上述 XML 依赖的底盘网格、仿真轮参数和无外部 IO 的仿真接口。仅为仿真模型；未包含 CAD 工程、整车或实机驱动。
