//
// Created by GZX on 2026/12/7.
//

#include "one_leg.h"

#include <stddef.h>

#include "CAN_receive.h"
#include "leg_force.h"
#include "leg_position.h"
#include "leg_speed.h"
#include "user_lib.h"

#define ONE_LEG_DEFAULT_TORQUE_LIMIT 8.0f

static const Joint_Motor_t *right_back_joint = NULL;
static const Joint_Motor_t *right_ahead_joint = NULL;
static uint8_t one_leg_inited = 0;

one_leg_test_t one_leg_test = {
    /* 初始偏置与方向参考 chassis_task.c 右腿参数，标定时可直接在线修改 */
    .phi1_dir = -1.0f,
    .phi1_offset = -2.40f,
    .phi4_dir = -1.0f,
    .phi4_offset = 4.25f,

    .enable_output = 0,
    .torque_phi1_sign = -1.0f,
    .torque_phi4_sign = -1.0f,
    .torque_limit = ONE_LEG_DEFAULT_TORQUE_LIMIT,

    .test_F = 0.0f,
    .test_Tp = 0.0f,
};

static float one_leg_clamp(float val, float limit)
{
    if (limit < 0.0f)
    {
        limit = -limit;
    }
    if (val > limit)
    {
        return limit;
    }
    if (val < -limit)
    {
        return -limit;
    }
    return val;
}

static void one_leg_update_kinematics(void)
{
    if (right_back_joint == NULL || right_ahead_joint == NULL)
    {
        return;
    }

    one_leg_test.raw_pos_back = right_back_joint->Position;
    one_leg_test.raw_pos_ahead = right_ahead_joint->Position;

    /* 1. 加偏置并对齐旋转方向，使之符合串联二连杆模型 */
    one_leg_test.phi1 = one_leg_test.phi1_dir * rad_format(one_leg_test.raw_pos_back + one_leg_test.phi1_offset);
    one_leg_test.phi4 = one_leg_test.phi4_dir * rad_format(one_leg_test.raw_pos_ahead + one_leg_test.phi4_offset);
    one_leg_test.d_phi1 = one_leg_test.phi1_dir * right_back_joint->Speed;
    one_leg_test.d_phi4 = one_leg_test.phi4_dir * right_ahead_joint->Speed;

    /* 2. 正运动学与速度雅可比解算，用于验证偏置后的虚拟腿长 L 与摆角 phi0 */
    leg_position((double)one_leg_test.phi1,
                 (double)one_leg_test.phi4,
                 &one_leg_test.L,
                 &one_leg_test.phi0);

    leg_speed((double)one_leg_test.d_phi1,
              (double)one_leg_test.d_phi4,
              (double)one_leg_test.phi1,
              (double)one_leg_test.phi4,
              &one_leg_test.d_L,
              &one_leg_test.d_phi0);
}

/**
 * @brief 右腿单腿测试初始化：获取右腿两个关节指针并确保电机使能
 */
void one_leg_right_init(void)
{
    right_back_joint = get_joint_right_back_measure_point();
    right_ahead_joint = get_joint_right_ahead_measure_point();

    if (right_back_joint->Status != 1 || right_ahead_joint->Status != 1)
    {
        Joint_motor_Init();
    }

    one_leg_inited = 1;
}

/**
 * @brief 步骤2专用：零力矩偏置标定（仅更新角度与VMC正运动学，下发0力矩）
 */
void one_leg_right_calibrate_step(void)
{
    if (!one_leg_inited)
    {
        one_leg_right_init();
    }

    one_leg_update_kinematics();

    one_leg_test.cmd_tor_back = 0.0f;
    one_leg_test.cmd_tor_ahead = 0.0f;
    CAN_cmd_joint1(0.0f);
    CAN_cmd_joint2(0.0f);
}

/**
 * @brief 步骤1专用：右腿单腿 VMC 测试（给定虚拟力 F 和摆杆力矩 Tp，解算并下发关节力矩）
 * @note  leg_force 输出的 T[0] 对应 phi1（右后关节 CAN_cmd_joint1），T[1] 对应 phi4（右前关节 CAN_cmd_joint2）
 */
void one_leg_right_vmc_step(float F, float Tp)
{
    if (!one_leg_inited)
    {
        one_leg_right_init();
    }

    if (right_back_joint->Status != 1 || right_ahead_joint->Status != 1)
    {
        Joint_motor_Init();
        CAN_cmd_joint1(0.0f);
        CAN_cmd_joint2(0.0f);
        return;
    }

    one_leg_update_kinematics();

    leg_force((double)F,
              (double)Tp,
              (double)one_leg_test.phi1,
              (double)one_leg_test.phi4,
              one_leg_test.T_vmc);

    if (one_leg_test.enable_output)
    {
        one_leg_test.cmd_tor_back = one_leg_clamp(
            one_leg_test.torque_phi1_sign * (float)one_leg_test.T_vmc[0],
            one_leg_test.torque_limit);
        one_leg_test.cmd_tor_ahead = one_leg_clamp(
            one_leg_test.torque_phi4_sign * (float)one_leg_test.T_vmc[1],
            one_leg_test.torque_limit);
    }
    else
    {
        one_leg_test.cmd_tor_back = 0.0f;
        one_leg_test.cmd_tor_ahead = 0.0f;
    }

    CAN_cmd_joint1(one_leg_test.cmd_tor_back);
    CAN_cmd_joint2(one_leg_test.cmd_tor_ahead);
}

/**
 * @brief 可直接放入 1ms 任务循环的右腿单腿测试入口
 */
void one_leg_right_test_task(void)
{
    if (!one_leg_inited)
    {
        one_leg_right_init();
    }

    one_leg_right_vmc_step(one_leg_test.test_F, one_leg_test.test_Tp);
}
