//
// Created by GZX on 2026/12/13.
//

#include "angle_test.h"

#include "CAN_receive.h"
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"
#include "right_joint_enable.h"

angle_test_t angle_test;

static const Joint_Motor_t *right_back_joint = NULL;
static const Joint_Motor_t *right_ahead_joint = NULL;
static uint8_t angle_test_inited = 0;
static rm26_leg_model_t right_leg_model;

static void angle_test_apply_mapping(void)
{
    rm26_leg_pose_t pose;
    float d_length;
    float d_theta;
    rm26_leg_status_e status;

    angle_test.d_hip_q1 = right_back_joint->Speed;
    angle_test.d_hip_q2 = right_ahead_joint->Speed;

    status = rm26_leg_solve(&right_leg_model,
                            angle_test.raw_pos_back,
                            angle_test.raw_pos_ahead,
                            angle_test.d_hip_q1,
                            angle_test.d_hip_q2,
                            &pose,
                            &d_length,
                            &d_theta);

    angle_test.model_status = (int32_t)status;
    angle_test.model_valid =
        (uint8_t)(status == RM26_LEG_OK);
    if (angle_test.model_valid)
    {
        angle_test.hip_q1 =
            g_rm26_leg_robot_parameters.right.input[0].offset_rad
            + g_rm26_leg_robot_parameters.right.input[0].direction
              * g_rm26_leg_robot_parameters.right.input[0].transmission_ratio
              * angle_test.raw_pos_back;
        angle_test.hip_q2 =
            g_rm26_leg_robot_parameters.right.input[1].offset_rad
            + g_rm26_leg_robot_parameters.right.input[1].direction
              * g_rm26_leg_robot_parameters.right.input[1].transmission_ratio
              * angle_test.raw_pos_ahead;
        angle_test.wheel_x = pose.wheel_x;
        angle_test.wheel_y = pose.wheel_y;
        angle_test.L = pose.length;
        angle_test.phi0 = pose.theta;
        angle_test.d_L = d_length;
        angle_test.d_phi0 = d_theta;
    }
    else
    {
        angle_test.hip_q1 = 0.0f;
        angle_test.hip_q2 = 0.0f;
        angle_test.wheel_x = 0.0f;
        angle_test.wheel_y = 0.0f;
        angle_test.L = 0.0;
        angle_test.phi0 = 0.0;
        angle_test.d_L = 0.0;
        angle_test.d_phi0 = 0.0;
    }
}

static void angle_test_send_zero_torque(void)
{
    angle_test.cmd_tor_back = 0.0f;
    angle_test.cmd_tor_ahead = 0.0f;

    CAN_cmd_joint1(0.0f);
    CAN_cmd_joint2(0.0f);
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);
}

static uint8_t angle_test_recover_right_motors(void)
{
    if (right_back_joint->Status != 1U || right_ahead_joint->Status != 1U)
    {
        RightJoint_AutoRecover(right_back_joint->Status,
                               right_ahead_joint->Status);
        angle_test_send_zero_torque();
        return 0U;
    }

    return 1U;
}

void angle_test_init(void)
{
    right_back_joint = get_joint_right_back_measure_point();
    right_ahead_joint = get_joint_right_ahead_measure_point();
    (void)rm26_leg_model_init(
        &right_leg_model,
        &g_rm26_leg_robot_parameters.right.linkage,
        &g_rm26_leg_robot_parameters.right.input[0],
        &g_rm26_leg_robot_parameters.right.input[1]);

    angle_test_send_zero_torque();
    (void)angle_test_recover_right_motors();
    angle_test_inited = 1;
}

uint8_t angle_test_update(void)
{
    // 首次进入：初始化关节指针与 RM26 模型，并恢复电机、下发零力矩
    if (!angle_test_inited)
    {
        angle_test_init();
    }

    // 关节反馈指针为空视为离线，置离线标志并下发零力矩保护
    if (right_back_joint == NULL || right_ahead_joint == NULL)
    {
        angle_test.motors_online = 0;
        angle_test_send_zero_torque();
        return 0U;
    }

    // 电机失联自动恢复；恢复失败则标记离线并退出本周期
    if (!angle_test_recover_right_motors())
    {
        angle_test.motors_online = 0;
        return 0U;
    }

    // 电机在线：读取两路编码器原始位置
    angle_test.motors_online = 1;
    angle_test.raw_pos_back = right_back_joint->Position;
    angle_test.raw_pos_ahead = right_ahead_joint->Position;

    // 原始角 -> 髋输入角映射，并经 RM26 模型正运动学解算轮心/腿长/摆角
    angle_test_apply_mapping();
    return 1U;
}

void angle_test_step(void)
{
    (void)angle_test_update();
    // 标定模式下始终下发零力矩，保持柔顺便于手动拖拽标定
    angle_test_send_zero_torque();
}

const angle_test_t *angle_test_get_measure_point(void)
{
    return &angle_test;
}
