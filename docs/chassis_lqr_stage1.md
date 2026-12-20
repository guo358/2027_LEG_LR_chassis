# 阶段一：控制器拆分与回归范围

- LQR/VMC 正常站立及原功率计算：application/chassis_control/chassis_lqr_controller.c。状态机仍在 Task/chassis_task.c，原支持力、增益与偏航准备仍在状态机前执行。
- 自救、起立及台阶位置计算保留原函数；这些函数尚未提取成可重入独立控制器。RL 仍是影子推理，不具有输出权。
- 控制器输出保留原格式：左/右 C620 电流计数和关节 1/2/3/4 DM 力矩。非真实 N·m 统一接口，不可据此直接并入 RL。
- send_task 单入口发送六电机。Joint_motor_Init 仍发送初始化/使能命令，关节状态未进入 1 时正常输出门控为零。
- 故障门控的 10 tick 超时（FreeRTOS 当前 1 kHz）、任一电机或遥控离线、任一关节驱动 Status != 1、无力模式及 NaN/Inf，均产生全零；自救模式仅轮为零。这有意收紧原故障行为，不属于逐帧等价。200 微秒间隔、线程调度和完整 CAN 时序需板上测量。

## 主机回归

在有 Python 和本机 gcc 的环境运行：

    python tests/chassis_control/run_lqr_regression.py
    python tests/chassis_control/run_position_regression.py
    python tests/chassis_control/run_output_gate_regression.py

LQR 比较 1000 组相同输入，覆盖站立、跳跃分支和功率分支；链接实际 VMC 与 KNN，但测试结构是精简主机模型，增益/支持力为预先输入，不是完整底盘任务回放。位置回归比较 600 组相同输入，覆盖自救/起立位置函数和台阶子状态，使用工程内真实逆运动学和 PID；测试使用右腿模型参数构造左右腿的合成数据，并不代表未标定的左腿或整机物理模型已验证；也未覆盖完整 FALLING_DOWN 外层状态转换。输出测试覆盖正常映射及故障门控，与旧版故障行为不是等价比较。参考文件保留拆分前控制器函数。

这些测试不能代替整机闭环、FDCAN 时序、看门狗、功率安全及实际硬件验收。旧功率计算可能存在零分母和右侧变量赋值等问题，本次为保留算法而未更改；后续应单独复核。严禁仅依据编译或主机回归就使 RL 接管或直接开展无保护测试。
