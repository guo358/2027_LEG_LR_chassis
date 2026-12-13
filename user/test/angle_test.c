//
// Created by GZX on 2026/12/13.
//

#include "angle_test.h"

#include <stddef.h>

#include "CAN_receive.h"
#include "leg_position.h"
#include "leg_speed.h"
#include "user_lib.h"

/*
 * 初始映射由竖直伸直/竖直收缩日志得到：
 *   伸直: raw_back=-0.2146, raw_ahead=-0.9539, 目标L=0.336m
 *   收缩: raw_back=-0.0443, raw_ahead=-1.2929, 目标L=0.110m
 *
 * 统一模型坐标：+x为车尾方向，+y为竖直向下，phi1从+x向+y为正。
 * 因此车尾方向phi0=0，竖直向下phi0=+pi/2，车头方向phi0=pi。
 *
 * 当前参数为临时参数，使用以下五个稳定点做最小二乘：
 *
 *   1. phi1固定0°，phi4从109.69°移动到29.29°的起点/终点；
 *   2. phi4固定29.29°，phi1从0°移动到180°的起点/终点；
 *   3. (phi1, phi4) = (0°, 90°)的单独标定点。
 *
 * 拟合结果：
 *   phi1 =  2.60005 * common - 1.19712 * delta + 0.46457
 *   phi4 = -0.29930 * common + 0.23223 * delta + 1.06366
 *
 * 注意：同一目标姿态(0°,29.29°)在两组日志中对应了明显不同的原始角，
 * 说明数据跨越了连杆分支或现有仿射模型不足。该组参数只用于临时测试，
 * 后续必须继续分离连杆分支并重新标定。
 */
angle_test_t angle_test = {
    .a11 = 2.60005f,
    .a12 = -1.19712f,
    .b1 = 0.46457f,
    .a21 = -0.29930f,
    .a22 = 0.23223f,
    .b2 = 1.06366f,
};

static const Joint_Motor_t *right_back_joint = NULL;
static const Joint_Motor_t *right_ahead_joint = NULL;
static uint8_t angle_test_inited = 0;

static void angle_test_apply_mapping(void)
{
    float common_rate;
    float delta_rate;

    angle_test.common = 0.5f * (angle_test.raw_pos_ahead + angle_test.raw_pos_back);
    angle_test.delta = angle_test.raw_pos_ahead - angle_test.raw_pos_back;

    /* 先在线性空间完成映射，再归一化到[-pi, pi]，避免先wrap原始角造成跳变。 */
    angle_test.phi1 = rad_format(angle_test.a11 * angle_test.common
                               + angle_test.a12 * angle_test.delta
                               + angle_test.b1);
    angle_test.phi4 = rad_format(angle_test.a21 * angle_test.common
                               + angle_test.a22 * angle_test.delta
                               + angle_test.b2);

    common_rate = 0.5f * (right_ahead_joint->Speed + right_back_joint->Speed);
    delta_rate = right_ahead_joint->Speed - right_back_joint->Speed;

    angle_test.d_phi1 = angle_test.a11 * common_rate
                      + angle_test.a12 * delta_rate;
    angle_test.d_phi4 = angle_test.a21 * common_rate
                      + angle_test.a22 * delta_rate;

    leg_position((double)angle_test.phi1,
                 (double)angle_test.phi4,
                 &angle_test.L,
                 &angle_test.phi0);
    leg_speed((double)angle_test.d_phi1,
              (double)angle_test.d_phi4,
              (double)angle_test.phi1,
              (double)angle_test.phi4,
              &angle_test.d_L,
              &angle_test.d_phi0);
}

static void angle_test_send_zero_torque(void)
{
    angle_test.cmd_tor_back = 0.0f;
    angle_test.cmd_tor_ahead = 0.0f;
    CAN_cmd_joint1(0.0f);
    CAN_cmd_joint2(0.0f);
}

/**
 * @brief 初始化右腿两路关节反馈，并保证测试从零力矩开始。
 */
void angle_test_init(void)
{
    right_back_joint = get_joint_right_back_measure_point();
    right_ahead_joint = get_joint_right_ahead_measure_point();

    if (right_back_joint->Status != 1 || right_ahead_joint->Status != 1)
    {
        Joint_motor_Init();
    }

    angle_test_send_zero_torque();
    angle_test_inited = 1;
}

/**
 * @brief 1ms周期标定测试：更新原始角、映射角、腿长，并持续发送零力矩。
 */
void angle_test_step(void)
{
    if (!angle_test_inited)
    {
        angle_test_init();
    }

    if (right_back_joint == NULL || right_ahead_joint == NULL
        || right_back_joint->Status != 1 || right_ahead_joint->Status != 1)
    {
        angle_test.motors_online = 0;
        Joint_motor_Init();
        angle_test_send_zero_torque();
        return;
    }

    angle_test.motors_online = 1;
    angle_test.raw_pos_back = right_back_joint->Position;
    angle_test.raw_pos_ahead = right_ahead_joint->Position;

    angle_test_apply_mapping();
    angle_test_send_zero_torque();
}

/**
 * @brief 在线更新六个映射参数，下一周期自动生效。
 */
void angle_test_set_mapping(float a11,
                            float a12,
                            float b1,
                            float a21,
                            float a22,
                            float b2)
{
    angle_test.a11 = a11;
    angle_test.a12 = a12;
    angle_test.b1 = b1;
    angle_test.a21 = a21;
    angle_test.a22 = a22;
    angle_test.b2 = b2;
}

const angle_test_t *angle_test_get_measure_point(void)
{
    return &angle_test;
}
