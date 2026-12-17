//
// Created by GZX on 2026/12/13.
//

#include "angle_test.h"

#include "main.h"
#include "CAN_receive.h"
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"
#include "right_joint_enable.h"

#define ANGLE_SIGN_TEST_TORQUE_NM       0.80f
#define ANGLE_CAN_TORQUE_SIGN_TEST_NM   1.00f

/* 已确认的CAD参考姿态原始编码器读数，保持CAN ID命名。 */
#define ANGLE_TEST_CAD_REF_0X001_RAD    (-0.580796f)
#define ANGLE_TEST_CAD_REF_0X002_RAD    ( 1.685168f)
#define ANGLE_TEST_DIRECTION_EPS_RAD    (0.000001f)

angle_test_t angle_test;

static const Joint_Motor_t *right_back_joint = NULL;
static const Joint_Motor_t *right_ahead_joint = NULL;
static uint8_t angle_test_inited = 0;
static uint8_t angle_test_previous_valid = 0;
static float angle_test_previous_back = 0.0f;
static float angle_test_previous_ahead = 0.0f;
static rm26_leg_model_t right_leg_model;

static uint8_t angle_test_status_online(uint8_t status)
{
    return (uint8_t)(status != 0x00U && status != 0x0DU);
}

static void angle_test_apply_mapping(void)
{
    rm26_leg_pose_t pose;
    float d_length;
    float d_theta;
    rm26_leg_status_e status;

    status = rm26_leg_solve(&right_leg_model,
                            angle_test.raw_pos_ahead,
                            angle_test.raw_pos_back,
                            right_ahead_joint->Speed,
                            right_back_joint->Speed,
                            &pose,
                            &d_length,
                            &d_theta);

    angle_test.model_status = (int32_t)status;
    angle_test.model_valid =
        (uint8_t)(status == RM26_LEG_OK);
    if (angle_test.model_valid)
    {
        angle_test.hip_q1 = pose.input_angle[0]; /* OE/thigh, 0x002 */
        angle_test.hip_q2 = pose.input_angle[1]; /* OB-side input, 0x001 */
        angle_test.d_hip_q1 = right_ahead_joint->Speed
            * right_leg_model.input[0].direction
            * right_leg_model.input[0].transmission_ratio;
        angle_test.d_hip_q2 = right_back_joint->Speed
            * right_leg_model.input[1].direction
            * right_leg_model.input[1].transmission_ratio;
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
        angle_test.d_hip_q1 = 0.0f;
        angle_test.d_hip_q2 = 0.0f;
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

/* 输出角度符号测试的扭矩指令：
 * 根据 motor_id 选择后关节(1)或前关节(2)电机施加给定 torque，
 * 并记录当前测试电机的状态信息，同时保持轮子电机零输出。 */
static void angle_test_sign_test_output(
    uint8_t motor_id,
    uint8_t phase,
    float torque)
{
    angle_test.sign_test_motor_id = motor_id;
    angle_test.sign_test_phase = phase;
    angle_test.sign_test_torque_cmd = torque;
    angle_test.cmd_tor_back = 0.0f;
    angle_test.cmd_tor_ahead = 0.0f;

    if (motor_id == 1U && right_back_joint != NULL
        && right_ahead_joint != NULL)
    {
        /* 后关节电机：施加扭矩并记录后关节状态，前关节置零 */
        angle_test.sign_test_position = right_back_joint->Position;
        angle_test.sign_test_speed = right_back_joint->Speed;
        angle_test.sign_test_status = right_back_joint->Status;
        angle_test.sign_test_other_speed = right_ahead_joint->Speed;
        angle_test.cmd_tor_back = torque;
        CAN_cmd_joint1(torque);
        CAN_cmd_joint2(0.0f);
    }
    else if (motor_id == 2U && right_back_joint != NULL
             && right_ahead_joint != NULL)
    {
        /* 前关节电机：施加扭矩并记录前关节状态，后关节置零 */
        angle_test.sign_test_position = right_ahead_joint->Position;
        angle_test.sign_test_speed = right_ahead_joint->Speed;
        angle_test.sign_test_status = right_ahead_joint->Status;
        angle_test.sign_test_other_speed = right_back_joint->Speed;
        angle_test.cmd_tor_ahead = torque;
        CAN_cmd_joint1(0.0f);
        CAN_cmd_joint2(torque);
    }
    else
    {
        /* 电机离线或 motor_id 无效：清空状态并输出零扭矩 */
        angle_test.sign_test_position = 0.0f;
        angle_test.sign_test_speed = 0.0f;
        angle_test.sign_test_status = 0U;
        angle_test.sign_test_other_speed = 0.0f;
        angle_test_send_zero_torque();
    }

    /* 轮子电机始终保持零输出 */
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);
}

static uint8_t angle_test_recover_right_motors(void)
{
    if (right_back_joint == NULL || right_ahead_joint == NULL)
    {
        angle_test_send_zero_torque();
        return 0U;
    }

    if (right_back_joint->Status != 1U || right_ahead_joint->Status != 1U)
    {
        RightJoint_AutoRecover(right_back_joint->Status,
                               right_ahead_joint->Status);
        angle_test_send_zero_torque();
        return 0U;
    }

    return 1U;
}

/* 右前电机持续正扭矩测试：每个调用周期重复下发同一指令。 */
void angle_test_sign_test_step(void)
{
    if (!angle_test_inited)
    {
        angle_test_init();
    }

    if (!angle_test.motors_online)
    {
        angle_test_sign_test_output(0U, 0U, 0.0f);
        return;
    }

    /* 右前电机0x002持续输出+0.8 Nm，右后电机0x001保持0 Nm。 */
    angle_test_sign_test_output(2U, 1U, ANGLE_SIGN_TEST_TORQUE_NM);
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
    angle_test.timestamp_ms = 0U;
    angle_test.raw_pos_back = 0.0f;
    angle_test.raw_pos_ahead = 0.0f;
    angle_test.raw_speed_back = 0.0f;
    angle_test.raw_speed_ahead = 0.0f;
    angle_test.raw_delta_back = 0.0f;
    angle_test.raw_delta_ahead = 0.0f;
    angle_test.raw_motion_sign_back = 0;
    angle_test.raw_motion_sign_ahead = 0;
    angle_test.online_back = 0U;
    angle_test.online_ahead = 0U;
    angle_test.motors_online = 0U;
    angle_test_previous_valid = 0U;
    angle_test_previous_back = 0.0f;
    angle_test_previous_ahead = 0.0f;
    angle_test.sign_test_motor_id = 0U;
    angle_test.sign_test_phase = 0U;
    angle_test.sign_test_torque_cmd = 0.0f;
    angle_test.sign_test_position = 0.0f;
    angle_test.sign_test_speed = 0.0f;
    angle_test.sign_test_status = 0U;
    angle_test.sign_test_other_speed = 0.0f;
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
        angle_test.online_back = 0U;
        angle_test.online_ahead = 0U;
        angle_test_send_zero_torque();
        return 0U;
    }

    angle_test.online_back =
        angle_test_status_online(right_back_joint->Status);
    angle_test.online_ahead =
        angle_test_status_online(right_ahead_joint->Status);

    // 电机失联自动恢复；恢复失败则标记离线并退出本周期
    if (!angle_test_recover_right_motors())
    {
        angle_test.motors_online = 0;
        return 0U;
    }

    // 电机在线：读取两路编码器原始位置
    angle_test.motors_online =
        (uint8_t)(angle_test.online_back && angle_test.online_ahead);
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

static void angle_test_capture_direction_telemetry(void)
{
    angle_test.raw_speed_back = right_back_joint->Speed;
    angle_test.raw_speed_ahead = right_ahead_joint->Speed;
    angle_test.raw_delta_back =
        angle_test.raw_pos_back - ANGLE_TEST_CAD_REF_0X001_RAD;
    angle_test.raw_delta_ahead =
        angle_test.raw_pos_ahead - ANGLE_TEST_CAD_REF_0X002_RAD;

    /* 符号表示最近一个采样周期的原始编码器增减。 */
    angle_test.raw_motion_sign_back = 0;
    angle_test.raw_motion_sign_ahead = 0;
    if (angle_test_previous_valid)
    {
        if (angle_test.raw_pos_back - angle_test_previous_back
            > ANGLE_TEST_DIRECTION_EPS_RAD)
        {
            angle_test.raw_motion_sign_back = 1;
        }
        else if (angle_test.raw_pos_back - angle_test_previous_back
                 < -ANGLE_TEST_DIRECTION_EPS_RAD)
        {
            angle_test.raw_motion_sign_back = -1;
        }

        if (angle_test.raw_pos_ahead - angle_test_previous_ahead
            > ANGLE_TEST_DIRECTION_EPS_RAD)
        {
            angle_test.raw_motion_sign_ahead = 1;
        }
        else if (angle_test.raw_pos_ahead - angle_test_previous_ahead
                 < -ANGLE_TEST_DIRECTION_EPS_RAD)
        {
            angle_test.raw_motion_sign_ahead = -1;
        }
    }

    angle_test_previous_back = angle_test.raw_pos_back;
    angle_test_previous_ahead = angle_test.raw_pos_ahead;
    angle_test_previous_valid = 1U;
}

static void angle_test_clear_direction_telemetry(void)
{
    angle_test.raw_speed_back = 0.0f;
    angle_test.raw_speed_ahead = 0.0f;
    angle_test.raw_delta_back = 0.0f;
    angle_test.raw_delta_ahead = 0.0f;
    angle_test.raw_motion_sign_back = 0;
    angle_test.raw_motion_sign_ahead = 0;
    angle_test_previous_valid = 0U;
}

void angle_test_encoder_direction_step(void)
{
    uint8_t update_ok;

    if (!angle_test_inited)
    {
        angle_test_init();
    }

    angle_test.timestamp_ms = HAL_GetTick();
    update_ok = angle_test_update();

    if (!update_ok || right_back_joint == NULL || right_ahead_joint == NULL)
    {
        angle_test_clear_direction_telemetry();
        angle_test_send_zero_torque();
        return;
    }

    angle_test_capture_direction_telemetry();

    /* 编码器方向测试保持零力矩。 */
    angle_test_send_zero_torque();
}

/*
 * 小幅零力矩手动测试：不运行IK、位置环或轨迹，每周期只更新反馈
 * 并发送两路零力矩。手动沿实际定义的逆时针方向移动轮心，观察USB
 * 输出的wheel_x、wheel_y和theta；在不跨越角度环绕点时，theta应增大。
 */
void angle_test_manual_wheel_ccw_step(void)
{
    angle_test_encoder_direction_step();
}

void angle_test_can_torque_sign_step(void)
{
    uint8_t update_ok;

    if (!angle_test_inited)
    {
        angle_test_init();
    }

    /* 只更新反馈和USB观测量，不调用零力矩测试函数。 */
    angle_test.timestamp_ms = HAL_GetTick();
    update_ok = angle_test_update();

    if (!update_ok || !angle_test.motors_online
        || right_back_joint == NULL || right_ahead_joint == NULL)
    {
        angle_test_clear_direction_telemetry();
        angle_test_send_zero_torque();
        return;
    }

    angle_test_capture_direction_telemetry();

    /*
     * 这里只发送+1.0 Nm到CAN，不经过
     * rm26_leg_torque_command()/torque_command_sign，测试的是CAN本身的
     * 正力矩符号。0x001和0x002同时输出，轮毂电机保持零输出。
     */
    angle_test.cmd_tor_back = ANGLE_CAN_TORQUE_SIGN_TEST_NM;
    angle_test.cmd_tor_ahead = ANGLE_CAN_TORQUE_SIGN_TEST_NM;
    angle_test.sign_test_motor_id = 3U; /* 3: 两路同时 */
    angle_test.sign_test_phase = 1U;
    angle_test.sign_test_torque_cmd = ANGLE_CAN_TORQUE_SIGN_TEST_NM;
    angle_test.sign_test_position = right_back_joint->Position;
    angle_test.sign_test_speed = right_back_joint->Speed;
    angle_test.sign_test_status = right_back_joint->Status;
    angle_test.sign_test_other_speed = right_ahead_joint->Speed;

    CAN_cmd_joint1(ANGLE_CAN_TORQUE_SIGN_TEST_NM); /* 0x001 */
    CAN_cmd_joint2(ANGLE_CAN_TORQUE_SIGN_TEST_NM); /* 0x002 */
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);
}

const angle_test_t *angle_test_get_measure_point(void)
{
    return &angle_test;
}
