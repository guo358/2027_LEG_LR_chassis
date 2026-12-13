//
// Created by GZX on 2026/12/7.
//

#include "one_leg.h"

#include <stddef.h>

#include "CAN_receive.h"
#include "leg_force.h"
#include "leg_position.h"
#include "leg_speed.h"
#include "PID.h"
#include "user_lib.h"

#define ONE_LEG_DEFAULT_TORQUE_LIMIT 2.0f
#define ONE_LEG_TARGET_L_M 0.30f
#define ONE_LEG_TARGET_FORWARD_RAD (5.0f * 0.01745329252f)
#define ONE_LEG_L_KP 500.0f
#define ONE_LEG_L_KD 20.0f
#define ONE_LEG_PHI_KP 40.0f
#define ONE_LEG_PHI_KD 3.0f
#define ONE_LEG_RISE_TEST_ENABLE 0
#define ONE_LEG_RISE_TARGET_L_M 0.30f
#define ONE_LEG_RISE_TARGET_PHI0 1.5707963f
#define ONE_LEG_RISE_L_STEP 0.0002f
#define ONE_LEG_RISE_ANGLE_KP 10.0f
#define ONE_LEG_RISE_ANGLE_MAX_OUT 2.0f
#define ONE_LEG_RISE_SPEED_KP 8.0f
#define ONE_LEG_RISE_SPEED_MAX_OUT 2.0f

static const Joint_Motor_t *right_back_joint = NULL;
static const Joint_Motor_t *right_ahead_joint = NULL;
static uint8_t one_leg_inited = 0;
static uint8_t one_leg_reference_captured = 0;
static float one_leg_free_phi0 = 0.0f;
static uint8_t one_leg_rise_inited = 0;
static float one_leg_rise_L_ref = 0.0f;
static gimbal_PID_t right_thigh_angle_pid;
static gimbal_PID_t right_knee_angle_pid;
static pid_type_def right_thigh_speed_pid;
static pid_type_def right_knee_speed_pid;

one_leg_test_t one_leg_test = {
    /* 初始偏置与方向参数，正式底盘右腿使用同一组标定结果 */
    .phi1_dir = -1.0f,
    .phi1_offset = -2.2495f,
    .phi4_dir = -1.0f,
    .phi4_offset = 0.1912f,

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

    /* 1. 0x002右前控制大腿phi1，0x001右后控制小腿phi4 */
    one_leg_test.phi1 = one_leg_test.phi1_dir * rad_format(one_leg_test.raw_pos_ahead + one_leg_test.phi1_offset);
    one_leg_test.phi4 = one_leg_test.phi4_dir * rad_format(one_leg_test.raw_pos_back + one_leg_test.phi4_offset);
    one_leg_test.d_phi1 = one_leg_test.phi1_dir * right_ahead_joint->Speed;
    one_leg_test.d_phi4 = one_leg_test.phi4_dir * right_back_joint->Speed;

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

    // 关节电机在线自检：任一关节失联则重新初始化并下发零力矩保护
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

    // 刷新当前关节角/角速度等运动学状态
    one_leg_update_kinematics();

    one_leg_test.cmd_tor_back = 0.0f;
    one_leg_test.cmd_tor_ahead = 0.0f;
    CAN_cmd_joint1(0.0f);
    CAN_cmd_joint2(0.0f);
}

/**
 * @brief 步骤1专用：右腿单腿 VMC 测试（给定虚拟力 F 和摆杆力矩 Tp，解算并下发关节力矩）
 * @note  leg_force 输出的 T[0] 对应 phi1（右前关节 CAN_cmd_joint2），T[1] 对应 phi4（右后关节 CAN_cmd_joint1）
 */
void one_leg_right_vmc_step(float F, float Tp)
{
    // 首次调用时完成关节指针获取与使能，保证后续可安全访问
    if (!one_leg_inited)
    {
        one_leg_right_init();
    }

    // 任一关节掉使能/异常时：重新使能并下发0力矩保护，本拍直接返回
    if (right_back_joint->Status != 1 || right_ahead_joint->Status != 1)
    {
        Joint_motor_Init();
        CAN_cmd_joint1(0.0f);
        CAN_cmd_joint2(0.0f);
        return;
    }

    // 更新运动学：由电机角度解出 phi1/phi4/L/phi0
    one_leg_update_kinematics();

    // 首次有效采样记录自由悬空摆角；目标腿长固定为0.30m
    if (!one_leg_reference_captured)
    {
        one_leg_free_phi0 = (float)one_leg_test.phi0;
        one_leg_reference_captured = 1;
    }

    float target_L = ONE_LEG_TARGET_L_M;
    float target_phi0 = one_leg_free_phi0 - ONE_LEG_TARGET_FORWARD_RAD;
    float target_F = F + ONE_LEG_L_KP * (target_L - (float)one_leg_test.L)
                       - ONE_LEG_L_KD * (float)one_leg_test.d_L;
    float target_Tp = Tp + ONE_LEG_PHI_KP * rad_format(target_phi0 - (float)one_leg_test.phi0)
                         - ONE_LEG_PHI_KD * (float)one_leg_test.d_phi0;

    // VMC 解算：由目标虚拟力与摆杆力矩经雅可比转置求出两关节力矩
    leg_force((double)target_F,
              (double)target_Tp,
              (double)one_leg_test.phi1,
              (double)one_leg_test.phi4,
              one_leg_test.T_vmc);

    // 使能输出时才真正下发 VMC 力矩，否则保持0力矩（调试安全开关）
    if (one_leg_test.enable_output)
    {
        // 乘方向符号并限幅，防止下发力矩超限
        one_leg_test.cmd_tor_back = one_leg_clamp(
            one_leg_test.torque_phi4_sign * (float)one_leg_test.T_vmc[1],
            one_leg_test.torque_limit);
        one_leg_test.cmd_tor_ahead = one_leg_clamp(
            one_leg_test.torque_phi1_sign * (float)one_leg_test.T_vmc[0],
            one_leg_test.torque_limit);
    }
    else
    {
        one_leg_test.cmd_tor_back = 0.0f;
        one_leg_test.cmd_tor_ahead = 0.0f;
    }

    // 下发最终力矩：右后0x001控制小腿，右前0x002控制大腿
    CAN_cmd_joint1(one_leg_test.cmd_tor_back);
    CAN_cmd_joint2(one_leg_test.cmd_tor_ahead);
}

/**
 * @brief 右腿单腿起立测试：逆运动学目标关节角 + 角度/速度串级PID
 */
void one_leg_right_rise_task(void)
{
    if (!one_leg_inited)
    {
        one_leg_right_init();
    }

    if (right_back_joint->Status != 1 || right_ahead_joint->Status != 1)
    {
        Joint_motor_Init();
        one_leg_test.cmd_tor_back = 0.0f;
        one_leg_test.cmd_tor_ahead = 0.0f;
        CAN_cmd_joint1(0.0f);
        CAN_cmd_joint2(0.0f);
        return;
    }

    one_leg_update_kinematics();

    // 首次进入时初始化大腿/小腿的角度-速度串级 PID
    if (!one_leg_rise_inited)
    {
        gimbal_PID_init(&right_thigh_angle_pid,
                        ONE_LEG_RISE_ANGLE_KP, 0.0f, 0.0f, 0.0f, 0.0f,
                        0.001f, ONE_LEG_RISE_ANGLE_MAX_OUT, 0.0f);
        PID_init(&right_thigh_speed_pid,
                 ONE_LEG_RISE_SPEED_KP, 0.0f, 0.0f, 0.0f,
                 0.001f, ONE_LEG_RISE_SPEED_MAX_OUT, 0.0f);
        gimbal_PID_init(&right_knee_angle_pid,
                        ONE_LEG_RISE_ANGLE_KP, 0.0f, 0.0f, 0.0f, 0.0f,
                        0.001f, ONE_LEG_RISE_ANGLE_MAX_OUT, 0.0f);
        PID_init(&right_knee_speed_pid,
                 ONE_LEG_RISE_SPEED_KP, 0.0f, 0.0f, 0.0f,
                 0.001f, ONE_LEG_RISE_SPEED_MAX_OUT, 0.0f);

        // 以当前腿长为起点，之后平滑逼近目标腿长
        one_leg_rise_L_ref = (float)one_leg_test.L;
        one_leg_rise_inited = 1;
    }

    // 腿长参考量按固定步长向目标值爬坡，避免阶跃冲击
    if (one_leg_rise_L_ref < ONE_LEG_RISE_TARGET_L_M)
    {
        one_leg_rise_L_ref += ONE_LEG_RISE_L_STEP;
        if (one_leg_rise_L_ref > ONE_LEG_RISE_TARGET_L_M)
        {
            one_leg_rise_L_ref = ONE_LEG_RISE_TARGET_L_M;
        }
    }
    else if (one_leg_rise_L_ref > ONE_LEG_RISE_TARGET_L_M)
    {
        one_leg_rise_L_ref -= ONE_LEG_RISE_L_STEP;
        if (one_leg_rise_L_ref < ONE_LEG_RISE_TARGET_L_M)
        {
            one_leg_rise_L_ref = ONE_LEG_RISE_TARGET_L_M;
        }
    }

    // 由目标腿长与目标姿态角反解出大腿/小腿目标关节角
    float phi1_ref = 0.0f;
    float phi4_ref = 0.0f;
    LegToJoint(one_leg_rise_L_ref,
               ONE_LEG_RISE_TARGET_PHI0,
               &phi1_ref,
               &phi4_ref);

    // 角度环(外环)输出目标角速度
    float thigh_speed_ref = gimbal_PID_calc(&right_thigh_angle_pid,
                                            one_leg_test.phi1,
                                            phi1_ref);
    float knee_speed_ref = gimbal_PID_calc(&right_knee_angle_pid,
                                           one_leg_test.phi4,
                                           phi4_ref);

    // 速度环(内环)输出目标力矩
    float thigh_torque = PID_calc(&right_thigh_speed_pid,
                                  one_leg_test.d_phi1,
                                  thigh_speed_ref);
    float knee_torque = PID_calc(&right_knee_speed_pid,
                                 one_leg_test.d_phi4,
                                 knee_speed_ref);

    // 记录 VMC 力矩：索引0为大腿，索引1为小腿
    one_leg_test.T_vmc[0] = (double)thigh_torque;
    one_leg_test.T_vmc[1] = (double)knee_torque;

    // 使能输出时才下发，乘方向符号并限幅；否则输出零力矩
    if (one_leg_test.enable_output)
    {
        one_leg_test.cmd_tor_back = one_leg_clamp(
            one_leg_test.torque_phi4_sign * knee_torque,
            one_leg_test.torque_limit);
        one_leg_test.cmd_tor_ahead = one_leg_clamp(
            one_leg_test.torque_phi1_sign * thigh_torque,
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

#if ONE_LEG_RISE_TEST_ENABLE
    one_leg_right_rise_task();
#else
    one_leg_right_calibrate_step();
#endif
}
