# LQR 原控制与 RL 影子推理（阶段 1/2）

本阶段没有 RL 电机输出，也没有运行时 RL/LQR 切换。LQR/VMC 站立计算及其原功率计算提取到 chassis_lqr_controller，原状态机继续管理自救、起立与台阶。支持力、增益和偏航准备仍由底盘任务计算；独立控制器接收预先准备的数据，尚非完全无状态的控制模块。owner 记录该周期实际执行的控制分支，PID_CONTROL_LEG_AND_WHEEL 属于腿位置/轮平衡的混合分支，当前归入 POSITION。

轮和四关节统一由 send_task 调用 chassis_motor_output_send 发送同一份快照，硬件发送不是同时发生。断遥控、任一电机离线/关节状态异常、快照超过 10 tick、关节命令非有限数或无力模式时发送全零；SELF_SAVING 轮命令为零而保留关节命令。该门控有意改变旧版某些故障分支行为，必须台架验证。初始化和重新使能仍通过 Joint_motor_Init 发专用 CAN 报文，与正常力矩输出入口分开。输出单位保持原接口：轮为 C620 电流计数，关节为 DM 力矩命令；不是统一为同一物理单位。send_task 以一次 200 微秒间隔顺序发送，轮的发送时序相比旧底盘任务发生变化，需测量。

影子任务在底盘初始化和电机在线等待结束后创建，20 tick 一次，优先级 idle+1，调用 X-CUBE-AI 生成网络。只读状态并写 `g_chassis_rl_shadow`，不产生任何电机命令。启动参考测试共 6 条，选自交付数据行 0、100、400、700、875、1130；与交付的 TorchScript 黄金输出比较，误差阈值 `1e-5 + 1e-5*abs(reference)`。交付包已有 ONNX 与 TorchScript 的离线比较报告，板端自检并非覆盖全部 1131 条，也不能替代整个数据集验证。`reference_done=1` 且 `reference_cases=6`、`reference_failed=0` 表示抽样通过；init 错误、输出非有限值或失败会显示错误。影子运行与该自检无控制权关系。

## 观察和测量

调试器读取 `g_chassis_rl_shadow`：

- `task_created`, `init_ok`, `init_error_type`, `init_error_code`：任务与网络初始化；0 表示未成功或尚未执行。
- `reference_done`, `reference_cases`, `reference_failed`, `reference_max_abs_error`：六条参考测试；失败数按错误元素或运行失败计数。
- `observation[35]`, `raw_action[6]`, `raw_q[4]`, `raw_dq[6]`, `gravity[3]`：最近成功样本。`sample_count`、`last_state_sequence` 和 `state_age_ticks` 标记有效性和采样年龄。跨调试器读取不是原子事务，请停止目标或比较前后序号。
- `inference_cycles_last`, `inference_cycles_max`, `inference_cycles_sum / sample_count`：DWT 周期计数，转换微秒为 cycles * 1e6 / `cpu_hz`。包含推理期间抢占的墙钟时间；参考自检不计入采样数。DWT 如被禁用、复位或其他代码占用，数值无效；计数器不会由本模块清零。系统频率变化需要重新确认 `cpu_hz`。
- `period_ticks_min/max/last`、`deadline_misses`：影子任务运行间隔（tick，当前配置 1 ms）；不能反映亚 tick 抖动。`g_chassis_control_timing` 为底盘循环起点 tick 间隔，`period_over_1_tick` 包含调度、原有延时和任务抢占，不能单独归因于推理。
- `stack_high_water_words`：影子任务剩余栈历史最小值，单位为 FreeRTOS 栈字；`heap_free_bytes` 是当前所有任务共享堆的剩余值。网络权重 203032 B、activation 1536 B 来自生成报告，栈和系统总 RAM 仍需链接 map/上板确认。

## 35 维映射和待确认事项

观测定义与交付包 `02_interface/observation_contract.md` 相同：0–2 速度命令，3 高度命令，4–6 陀螺仪，7–9 投影重力，10–15 关节位置，16–21 关节速度，22–27 前一次影子动作，28–34 正常模式向量。网络没有输出到电机，前一次影子动作不是车辆实际动作，故影子输出不等于同一策略接管闭环时的结果。

- 关节顺序临时按 `Left_Ahead, Left_Back, Right_Ahead, Right_Back` 读取；仿真使用 crank/thigh，名称对应、各关节正负号和零点尚未建立。`joint_sign` 和 `joint_offset` 是临时单位映射，**不是标定结果**。左腿 `rm26_leg_parameters.c` 中输入仍未配置。轮速来自已有 `speed_rads`（源码按 268/17 减速比计算），左右方向和真实减速比需要复核。
- `INS_projected_gravity` 将原 IMU 四元数计算的重力向量按现有角速度的轴映射 `(y,-x,-z)` 转到暂定底盘坐标，静置水平时应接近 `[0,0,-1]`。正滚转、正俯仰和角速度的方向必须通过实车手动倾斜核对；IMU 坐标和仿真坐标尚未证明一致。采样快照只能保证复制时的局部一致性，并不提供各 CAN 电机反馈的统一采样时刻。
- 当前 `L_set` 是腿长，不一定是模型要求的机身高度；常规跟随时 `wz_set` 也未必是模型所需偏航速度指令。`calibration_confirmed` 恒为 0，不能将影子观测或策略用于控制。
- 前 4 关节采用 `q + 0.32033`，两轮位置固定为 0；角速度先限幅再乘 0.1，角速度观测先限幅再乘 0.5。原始数值不代表映射正确。

## 构建范围与上板

工程使用 CLion 配合 CMake/GCC，AI 运行库使用 `NetworkRuntime1020_CM7_GCC.a`。

已完成 CMake/GCC Debug 编译；尚未烧录或进行实体测试。首次上板应在禁止运动或受控的台架上，确认遥控急停、旧控制器、输出快照、参考测试和周期统计。原工程的机械标定、网络生成权重与交付 ONNX 对应关系、完整数值一致性、上板性能及 LQR 修改前后回放都尚待独立核验。
