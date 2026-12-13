//
// Created by GZX on 2026/12/7.
//

#ifndef BALANCED_INFANTRY_ONE_LEG_H
#define BALANCED_INFANTRY_ONE_LEG_H

#include <stdint.h>

typedef struct
{
    /* 1. 关节电机偏置与方向参数（模型：phi1为大腿绝对角，phi4为膝关节相对角） */
    float phi1_dir;
    float phi1_offset;
    float phi4_dir;
    float phi4_offset;

    /* 2. VMC 力矩输出方向符号与安全开关 */
    uint8_t enable_output;     /* 0: 仅标定观测(力矩发0); 1: 使能VMC力矩输出 */
    float torque_phi1_sign;    /* T[0] -> 右前关节(phi1，大腿摆动)方向符号: +1 或 -1 */
    float torque_phi4_sign;    /* T[1] -> 右后关节(phi4，小腿收缩)方向符号: +1 或 -1 */
    float torque_limit;        /* 单腿测试安全力矩限幅 (N*m) */

    /* 3. 测试输入虚拟力 */
    float test_F;              /* 沿虚拟腿方向推力 (N) */
    float test_Tp;             /* 虚拟摆杆力矩 (N*m) */

    /* 4. 实时观测反馈（用于调试器 / VOFA+ 标定偏置与验证VMC） */
    float raw_pos_back;        /* 右后关节0x001原始位置 (rad)，对应phi4 */
    float raw_pos_ahead;       /* 右前关节0x002原始位置 (rad)，对应phi1 */
    float phi1;                /* 加偏置后大腿角 (rad) */
    float phi4;                /* 加偏置后膝关节相对角 (rad) */
    float d_phi1;
    float d_phi4;

    double L;                  /* VMC 解算虚拟腿长 (m) */
    double phi0;               /* VMC 解算虚拟摆角 (rad) */
    double d_L;                /* 虚拟腿长变化率 (m/s) */
    double d_phi0;             /* 虚拟摆角角速度 (rad/s) */

    double T_vmc[2];           /* leg_force 输出: T_vmc[0]对应phi1, T_vmc[1]对应phi4 */
    float cmd_tor_back;        /* 实际下发给右后关节(0x01)的力矩 */
    float cmd_tor_ahead;       /* 实际下发给右前关节(0x02)的力矩 */
} one_leg_test_t;

extern one_leg_test_t one_leg_test;

void one_leg_right_init(void);
void one_leg_right_calibrate_step(void);
void one_leg_right_vmc_step(float F, float Tp);
void one_leg_right_rise_task(void);
void one_leg_right_test_task(void);

#endif //BALANCED_INFANTRY_ONE_LEG_H
