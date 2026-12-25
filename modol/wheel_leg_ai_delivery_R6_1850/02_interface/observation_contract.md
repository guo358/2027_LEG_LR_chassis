# 观测接口（`R6_1850` · 含跳跃模式向量）

`observation` 为 float32 `[N, 35]`，零基索引。单步推理传 `[1, 35]`；无历史帧堆叠，上一周期动作单独放在 `[22..27]`。

| 索引（含端点） | 内容 | 预处理 |
|---|---|---|
| `0–2` | 机体前向命令 `vx`（支持 `±3.5 m/s`）、侧向命令（恒 `0`）、偏航角速度命令 `wz`（支持 `±10 rad/s`） | `clip([vx, 0, wz], -100, 100)` |
| `3` | 目标常规腿高指令 `h`（m，支持 **`0.20 ~ 0.402 m`**，默认 `0.265 m`；`0.402 m` 对应实测髋→轮腿长 `33.08 cm`） | `clip(h, 0, 1) * 5.0`（指令值，不是实测高度） |
| `4–6` | 机体系（FLU）角速度 `wx, wy, wz`（rad/s） | 先限幅 `±100`，再乘 `0.5` |
| `7–9` | 机体系单位重力方向投影 | `R_body_to_world.T @ [0, 0, -1]`，水平直立约 `[0, 0, -1]`，限幅 `±100` |
| `10–15` | 关节角相对默认站立位偏差（rad） | 前四项 `q_pol - (-0.32033)`，后两项（左右轮）**固定置 `0.0`**，限幅 `±100` |
| `16–21` | 四关节 + 两轮角速度（rad/s） | 先限幅 `±200`，再乘 `0.1` |
| `22–27` | 上一周期发出的原始动作 `raw_action` | 限幅 `±100`，重置后全为 `0.0` |
| `28–34` | **控制模式向量 `ctrl_mode_obs`**（7 维） | **常规模式**：`[1, 0, 0, 0, 0, 0, 0]`；<br>**跳跃模式**：`[0, 0, 0, 0, 1, peak_height * 5.0, phase]` |

## 跳跃模式 `obs[28..34]` 触发协议（`BallisticJumpController`）

- 跳跃通过 **`obs[28..34]` 状态机** 触发；**强烈推荐触发后先预蹲到 `h = 0.20 m`（约 `0.14~0.16 s`）再切入跳跃态**，可将 20 cm 台阶轮底净空从 `0.25~0.33 m` 提升到 **`0.34~0.40 m`**。
- 触发一次跳跃时，给定目标峰高 `h_peak ∈ [0.48, 0.72] m`（推荐常规跳 `0.62 m`、20 cm 高台阶 `0.72 m`），按以下公式算总时长 `duration`（单位 s）：
  - 常量：`push_start_height = 0.21`，`max_release_height = 0.38`，`pt = 0.24`，`exit_scale = 1.35`，`min_duration = 0.36`，`g = 9.81`
  - `disc = (g * pt)^2 + 8 * g * max(h_peak - 0.21, 0)`
  - `raw_vz = 0.5 * (-g * pt + sqrt(disc))`
  - `rel_h = min(0.21 + 0.5 * raw_vz * pt, 0.38)`
  - `vz = sqrt(max(2 * g * (h_peak - rel_h), 0))`
  - `duration = max(pt + (vz / g) * exit_scale, min_duration)`
    - 典型值：`h_peak = 0.62 m` → `duration ≈ 0.538 s`（27 拍）；`h_peak = 0.72 m` → `duration ≈ 0.596 s`（30 拍）。
- 每个 50 Hz 周期（`dt = 0.02 s`）：`elapsed += 0.02`，若 `elapsed < duration`，则 `phase = clamp(elapsed / duration, 0, 1)`，写入：
  `obs[28..34] = [0, 0, 0, 0, 1, h_peak * 5.0, phase]`
- 当 `elapsed >= duration` 时自动复位退出跳跃，`obs[28..34]` 回到 `[1, 0, 0, 0, 0, 0, 0]`。
- 关节固定顺序：`[0] left_front1 (left_crank)`、`[1] left_rear1 (left_thigh)`、`[2] right_front1 (right_crank)`、`[3] right_rear1 (right_thigh)`、`[4] left_wheel`、`[5] right_wheel`。ONNX 内部无额外归一化。
