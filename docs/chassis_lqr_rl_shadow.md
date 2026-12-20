# LQR 原控制与 RL 影子推理（阶段 1/2）

本阶段没有 RL 电机输出，也没有运行时 RL/LQR 切换。`chassis_control_run` 是现有状态机的接入点，当前唯一候选控制器仍是 `chassis_control_loop`；自救、起立、台阶、LQR、VMC 和功率代码没有迁移或重新实现。`owner` 是根据执行后状态推断的诊断标签，不是安全许可，状态跳变的当周期可能与实际计算分支不同。

CMake GCC 工程定义 `CHASSIS_CONTROL_INTEGRATION`。底盘控制后发布完整输出快照；轮任务和关节发送任务分别读取快照。每次读取内部一致，但两个任务可能读取不同序号，CAN 发送也不同步；这不是跨任务同步屏障。没有新增超时限幅、故障仲裁，也没有改变原任务的周期、功率算法和故障判断。快照改变了并发读写时的时序，不能据此声称与原固件所有输入输出完全相同。保留的原 send_task 故障分支可先发送零再继续执行后续分支，必须另行评估；此次没有修改原控制逻辑。底盘任务卡住时快照也可能过期，不能视为看门狗。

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

当前交付的 AI 运行库仅 `NetworkRuntime1020_CM7_GCC.a`，集成面向 CMake/GCC。已有 Keil 工程使用 ARMCC5；它不定义集成宏，保留原控制路径且不提供阶段 1/2 的新功能。要在 Keil 实现影子任务，需获得匹配 ARMCC 的 AI 运行库或切换受支持工具链，并加入网络和新增文件；不能把 GCC 静态库直接当作已验证的 ARMCC 库。

未执行编译、烧录或实体测试。首次上板应在禁止运动或受控的台架上，确认遥控急停、旧控制器、输出快照、参考测试和周期统计。原工程的机械标定、网络生成权重与交付 ONNX 对应关系、完整数值一致性、上板性能及 LQR 修改前后回放都尚待独立核验。
