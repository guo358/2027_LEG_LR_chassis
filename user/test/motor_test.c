#include "motor_test.h"

#include <math.h>

#include "CAN_receive.h"
#include "PID.h"
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"
#include "right_joint_enable.h"

#define MOTOR_TEST_CTRL_DT_S              0.001f
#define MOTOR_TEST_Q_RAMP_RAD_S           0.120f
#define MOTOR_TEST_ANGLE_KP               8.0f
#define MOTOR_TEST_SPEED_SET_MAX_RAD_S    0.500f
#define MOTOR_TEST_SPEED_KP               6.0f
#define MOTOR_TEST_TORQUE_LIMIT_NM        1.2f
#define MOTOR_TEST_Q_TOLERANCE_RAD        0.015f
#define MOTOR_TEST_SPEED_TOLERANCE_RAD_S  0.050f
#define MOTOR_TEST_POSE_TOLERANCE_M       0.003f
#define MOTOR_TEST_HOLD_CYCLES            200U

motor_test_t motor_test;

static const Joint_Motor_t *right_back_joint;
static const Joint_Motor_t *right_ahead_joint;
static rm26_leg_model_t right_leg_model;
static gimbal_PID_t back_angle_pid;
static gimbal_PID_t ahead_angle_pid;
static pid_type_def back_speed_pid;
static pid_type_def ahead_speed_pid;
static uint8_t motor_test_inited;
static uint8_t trajectory_started;
static uint16_t hold_cycles;

static float motor_test_limit(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

static void motor_test_move_toward(
    float *current,
    float target,
    float max_step)
{
    /* IK already selected an unwrapped target near the encoder seed. */
    const float delta = target - *current;

    if (fabsf(delta) <= max_step) {
        *current = target;
    } else if (delta > 0.0f) {
        *current += max_step;
    } else {
        *current -= max_step;
    }
}

static void motor_test_clear_torque(void)
{
    motor_test.torque_back = 0.0f;
    motor_test.torque_ahead = 0.0f;
    CAN_cmd_joint1(0.0f);
    CAN_cmd_joint2(0.0f);
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);
}

static void motor_test_clear_pid(void)
{
    gimbal_PID_init(&back_angle_pid,
                    MOTOR_TEST_ANGLE_KP, 0.0f, 0.0f, 0.0f, 0.0f,
                    MOTOR_TEST_CTRL_DT_S,
                    MOTOR_TEST_SPEED_SET_MAX_RAD_S, 0.0f);
    gimbal_PID_init(&ahead_angle_pid,
                    MOTOR_TEST_ANGLE_KP, 0.0f, 0.0f, 0.0f, 0.0f,
                    MOTOR_TEST_CTRL_DT_S,
                    MOTOR_TEST_SPEED_SET_MAX_RAD_S, 0.0f);
    PID_init(&back_speed_pid,
             MOTOR_TEST_SPEED_KP, 0.0f, 0.0f, 0.0f,
             MOTOR_TEST_CTRL_DT_S, MOTOR_TEST_TORQUE_LIMIT_NM, 0.0f);
    PID_init(&ahead_speed_pid,
             MOTOR_TEST_SPEED_KP, 0.0f, 0.0f, 0.0f,
             MOTOR_TEST_CTRL_DT_S, MOTOR_TEST_TORQUE_LIMIT_NM, 0.0f);
}

static void motor_test_start_trajectory(void)
{
    float target_q1;
    float target_q2;
    rm26_leg_status_e inverse_status;

    inverse_status = rm26_leg_inverse(
        &right_leg_model,
        MOTOR_TEST_TARGET_HEIGHT_M,
        MOTOR_TEST_TARGET_THETA_RAD,
        motor_test.q1,
        motor_test.q2,
        &target_q1,
        &target_q2);

    motor_test.inverse_status = (int32_t)inverse_status;
    if (inverse_status != RM26_LEG_OK) {
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    /* The common IK applies turn selection, limits and both CAD branches. */
    motor_test.q1_target = target_q1;
    motor_test.q2_target = target_q2;
    motor_test.q1_set = motor_test.q1;
    motor_test.q2_set = motor_test.q2;
    motor_test.stand_complete = 0U;
    motor_test.state = MOTOR_TEST_MOVING;
    trajectory_started = 1U;
    hold_cycles = 0U;
    motor_test_clear_pid();
}

static uint8_t motor_test_read_and_solve(void)
{
    rm26_leg_pose_t pose;
    float d_length;
    float d_theta;
    rm26_leg_status_e status;

    motor_test.q1 = right_back_joint->Position;
    motor_test.q2 = right_ahead_joint->Position;
    motor_test.dq1 = right_back_joint->Speed;
    motor_test.dq2 = right_ahead_joint->Speed;

    status = rm26_leg_solve(
        &right_leg_model,
        motor_test.q1,
        motor_test.q2,
        motor_test.dq1,
        motor_test.dq2,
        &pose,
        &d_length,
        &d_theta);
    (void)d_length;
    (void)d_theta;

    motor_test.model_status = (int32_t)status;
    motor_test.model_valid = (uint8_t)(status == RM26_LEG_OK);
    if (motor_test.model_valid) {
        motor_test.wheel_x = pose.wheel_x;
        motor_test.wheel_y = pose.wheel_y;
        motor_test.length = pose.length;
        motor_test.theta = pose.theta;
    }
    return motor_test.model_valid;
}

static void motor_test_output_torque(void)
{
    float back_angle_output;
    float ahead_angle_output;
    float back_speed_output;
    float ahead_speed_output;

    back_angle_output = gimbal_PID_calc(
        &back_angle_pid, motor_test.q1, motor_test.q1_set);
    ahead_angle_output = gimbal_PID_calc(
        &ahead_angle_pid, motor_test.q2, motor_test.q2_set);
    back_speed_output = PID_calc(
        &back_speed_pid, motor_test.dq1, back_angle_output);
    ahead_speed_output = PID_calc(
        &ahead_speed_pid, motor_test.dq2, ahead_angle_output);

    /* Retain the existing CAN sign, now defined by the common mapping. */
    motor_test.torque_back = motor_test_limit(
        rm26_leg_torque_command(&right_leg_model, 0U, back_speed_output),
        MOTOR_TEST_TORQUE_LIMIT_NM);
    motor_test.torque_ahead = motor_test_limit(
        rm26_leg_torque_command(&right_leg_model, 1U, ahead_speed_output),
        MOTOR_TEST_TORQUE_LIMIT_NM);

    CAN_cmd_joint1(motor_test.torque_back);
    CAN_cmd_joint2(motor_test.torque_ahead);
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);
}

static void motor_test_update_completion(void)
{
    const float target_x = MOTOR_TEST_TARGET_HEIGHT_M
                           * cosf(MOTOR_TEST_TARGET_THETA_RAD);
    const float target_y = MOTOR_TEST_TARGET_HEIGHT_M
                           * sinf(MOTOR_TEST_TARGET_THETA_RAD);
    const float q1_error = fabsf(motor_test.q1 - motor_test.q1_target);
    const float q2_error = fabsf(motor_test.q2 - motor_test.q2_target);
    const uint8_t q_reached =
        (uint8_t)(q1_error < MOTOR_TEST_Q_TOLERANCE_RAD
                  && q2_error < MOTOR_TEST_Q_TOLERANCE_RAD);
    const uint8_t speed_reached =
        (uint8_t)(fabsf(motor_test.dq1)
                      < MOTOR_TEST_SPEED_TOLERANCE_RAD_S
                  && fabsf(motor_test.dq2)
                      < MOTOR_TEST_SPEED_TOLERANCE_RAD_S);
    uint8_t pose_reached = 0U;

    if (motor_test.model_valid) {
        const float error_x = motor_test.wheel_x - target_x;
        const float error_y = motor_test.wheel_y - target_y;
        pose_reached = (uint8_t)(
            sqrtf(error_x * error_x + error_y * error_y)
            < MOTOR_TEST_POSE_TOLERANCE_M);
    }

    if (q_reached && speed_reached && pose_reached) {
        if (hold_cycles < MOTOR_TEST_HOLD_CYCLES) {
            ++hold_cycles;
        }
        if (hold_cycles >= MOTOR_TEST_HOLD_CYCLES) {
            motor_test.stand_complete = 1U;
            motor_test.state = MOTOR_TEST_HOLDING;
        }
    } else {
        hold_cycles = 0U;
    }
}

void motor_test_init(void)
{
    right_back_joint = get_joint_right_back_measure_point();
    right_ahead_joint = get_joint_right_ahead_measure_point();

    /* 初始化时恢复右后0x001和右前0x002电机使能。 */
    if (right_back_joint != NULL && right_ahead_joint != NULL)
    {
        RightJoint_AutoRecover(right_back_joint->Status,
                               right_ahead_joint->Status);
    }

    motor_test.model_status = (int32_t)rm26_leg_model_init(
        &right_leg_model,
        &g_rm26_leg_robot_parameters.right.linkage,
        &g_rm26_leg_robot_parameters.right.input[0],
        &g_rm26_leg_robot_parameters.right.input[1]);

    motor_test.state = MOTOR_TEST_READY;
    motor_test.online = 0U;
    motor_test.model_valid = 0U;
    motor_test.stand_complete = 0U;
    motor_test.inverse_status = (int32_t)RM26_LEG_ERR_UNCONFIGURED;
    motor_test.setpoint_status = (int32_t)RM26_LEG_ERR_UNCONFIGURED;
    trajectory_started = 0U;
    hold_cycles = 0U;
    motor_test_clear_pid();
    motor_test_clear_torque();
    motor_test_inited = 1U;
}

/* 虚拟腿长算法测试步进：闭环移动到20 cm目标高度并保持。 */
void motor_test_virtual_leg_length_step(void)
{
    const float q_step =
        MOTOR_TEST_Q_RAMP_RAD_S * MOTOR_TEST_CTRL_DT_S;
    float next_q1;
    float next_q2;
    float d_length;
    float d_theta;
    rm26_leg_pose_t next_pose;
    rm26_leg_status_e next_status;

    if (!motor_test_inited) {
        motor_test_init();
    }

    if (right_back_joint == NULL || right_ahead_joint == NULL
        || right_back_joint->Status != 1U
        || right_ahead_joint->Status != 1U) {
        motor_test.online = 0U;
        motor_test.state = MOTOR_TEST_READY;
        trajectory_started = 0U;
        hold_cycles = 0U;
        motor_test_clear_pid();
        motor_test_clear_torque();
        return;
    }

    motor_test.online = 1U;
    /* Keep an online fault latched until explicit re-init or reconnect. */
    if (motor_test.state == MOTOR_TEST_FAULT) {
        motor_test_clear_torque();
        return;
    }
    if (!motor_test_read_and_solve()) {
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test.stand_complete = 0U;
        motor_test_clear_torque();
        return;
    }

    if (!trajectory_started) {
        motor_test_start_trajectory();
        if (motor_test.state == MOTOR_TEST_FAULT) {
            return;
        }
    }

    next_q1 = motor_test.q1_set;
    next_q2 = motor_test.q2_set;
    motor_test_move_toward(&next_q1, motor_test.q1_target, q_step);
    motor_test_move_toward(&next_q2, motor_test.q2_target, q_step);
    /* Do not send a setpoint across a forbidden CAD branch or singularity. */
    next_status = rm26_leg_solve(&right_leg_model, next_q1, next_q2,
                                0.0f, 0.0f, &next_pose, &d_length, &d_theta);
    motor_test.setpoint_status = (int32_t)next_status;
    if (next_status != RM26_LEG_OK) {
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test.stand_complete = 0U;
        motor_test_clear_torque();
        return;
    }
    motor_test.q1_set = next_q1;
    motor_test.q2_set = next_q2;
    motor_test_output_torque();
    motor_test_update_completion();
}

/* 保留原测试入口，兼容已有任务调用。 */
void motor_test_step(void)
{
    motor_test_virtual_leg_length_step();
}

const motor_test_t *motor_test_get_measure_point(void)
{
    return &motor_test;
}
