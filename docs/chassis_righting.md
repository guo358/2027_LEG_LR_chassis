# LR 倒地自启

默认配置 `CHASSIS_RL_CONTROL_ENABLE=1`。保持原有使能条件，从无力切入本地 LOCAL 或 CAN 7/9 时，`chassis_rl_request_righting()` 启动一次恢复。正常行驶时不会因为某个倾角读数擅自重新使能。故障锁存后须先退回无力，排除故障再使能。

## 模块边界

`application/chassis_control/chassis_righting.c` 只处理反馈和恢复力矩，不访问电机总线或神经网络。每次尝试从全零的 `righting_state_t` 开始。时间单位为 ms，角度为 rad，力矩为 N·m。输入重力方向为 FLU 机体系的单位向下向量。关节和轮毂都使用策略坐标，顺序为左曲柄、左大腿、右曲柄、右大腿、左轮、右轮。

`chassis_rl_controller.c` 负责轴向换算、传感器保护、动作新鲜度检查及 120 ms 交接。旧版 LQR 路径和 RL 正常平衡参数保持原样。

## 动作与调试

| 阶段 | 动作 | 观察量 |
| --- | --- | --- |
| SIDE | 接地侧撑起，另一侧避让，双轮零输出 | 重力横向分量、两侧关节差角 |
| FLIP | 翻转时沿固定方向扫腿，用不同的进入和退出阈值防止来回换向 | sweeping、左右公共角差、travel |
| TUCK | 根据俯仰回收，检测机身长时间躺平且关节仍可运动的情况 | tuck_quiet_ms、assist_count |
| SUPPORT | 辅助摆腿结束后短时保持关节参考，轮毂接住机身 | wheel_mix、rollback_nm |
| STABILIZE | 检查双腿同步、关节跟踪、机身姿态及轮速，连续稳定后允许交接 | stable_ms、blending |

参考 [Horizon 控制实现](https://github.com/Cofallen/Horizon_2026_Bigleg/tree/main/Rm_Code/DM_H7_Master/User/Leg)。本车使用同侧两链轮的公共角控制摆动，差角控制伸缩。侧撑和辅助翻身使用受限的位置误差或姿态补偿，未移植 Horizon 的电流环。恢复时轮毂速度反馈在约 ±18 rad/s 开始限制同向驱动力矩，实际转速可因冲击超出此值。

每次尝试总时限 8 s，每个关节累计参考行程上限 18.85 rad，持续堵转 500 ms 后退出。故障码 8 包括调度间隔超过 10 ms、累计行程超限或总超时，9 表示反馈无效，10 表示堵转或恢复无进展，11 表示交接失稳。故障时优先查反馈、机械干涉和行程，保留保护阈值。

## 复测

在 LEG_chassis_LR 根目录运行。整车仿真需要 NumPy、MuJoCo 和 Torch，支持通过 LR_TEST_MJB 指定已有模型。

```powershell
gcc -std=c11 -Wall -Wextra -Werror -Iapplication/chassis_control tests/chassis_control/test_righting_trajectory.c application/chassis_control/chassis_righting.c -o build/righting_test.exe
./build/righting_test.exe
python -B tests/chassis_control/run_rl_stance_regression.py
python -B tests/chassis_control/run_lqr_regression.py
python -B tests/chassis_control/run_righting_sim.py
```
