#include "motor_test.h"

#include "CAN_receive.h"
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"

/* This task is intentionally an observation-only hardware test. */
#define MOTOR_TEST_REFERENCE_Q1_RAD  (-0.580796f)
#define MOTOR_TEST_REFERENCE_Q2_RAD  (1.685168f)

motor_test_t motor_test;

static const Joint_Motor_t *right_back_joint;
static const Joint_Motor_t *right_ahead_joint;
static rm26_leg_model_t right_leg_model;
static uint8_t motor_test_inited;

static uint8_t motor_test_status_online(uint8_t status)
{
    /* Match Joint_motor_Init(): 0x00 is uninitialized and 0x0D is timeout;
     * other reported motor states carry a valid feedback frame. */
    return (uint8_t)(status != 0x00U && status != 0x0DU);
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

static void motor_test_set_reference_targets(void)
{
    /* The observed raw encoder values define the CAD reference pose.
     * Active-member targets are the corresponding CAD absolute angles, i.e.
     * the configured offsets plus the observed raw reference values. */
    motor_test.q1_set = MOTOR_TEST_REFERENCE_Q1_RAD;
    motor_test.q2_set = MOTOR_TEST_REFERENCE_Q2_RAD;
    motor_test.q1_target = MOTOR_TEST_REFERENCE_Q1_RAD;
    motor_test.q2_target = MOTOR_TEST_REFERENCE_Q2_RAD;
    /* Model order is q1=OE/0x002 and q2=OB-side/0x001; raw telemetry
     * fields q1/q2 remain in CAN order 0x001/0x002. */
    motor_test.active_q1_target =
        right_leg_model.input[0].offset_rad
        + right_leg_model.input[0].direction
          * right_leg_model.input[0].transmission_ratio
          * MOTOR_TEST_REFERENCE_Q2_RAD;
    motor_test.active_q2_target =
        right_leg_model.input[1].offset_rad
        + right_leg_model.input[1].direction
          * right_leg_model.input[1].transmission_ratio
          * MOTOR_TEST_REFERENCE_Q1_RAD;
}

static uint8_t motor_test_read_and_solve(void)
{
    rm26_leg_pose_t pose;
    float d_length;
    float d_theta;
    rm26_leg_status_e status;

    motor_test.timestamp_ms = HAL_GetTick();
    motor_test.q1 = right_back_joint->Position;
    motor_test.q2 = right_ahead_joint->Position;
    motor_test.dq1 = right_back_joint->Speed;
    motor_test.dq2 = right_ahead_joint->Speed;

    status = rm26_leg_solve(
        &right_leg_model,
        motor_test.q2,
        motor_test.q1,
        motor_test.dq2,
        motor_test.dq1,
        &pose,
        &d_length,
        &d_theta);
    (void)d_length;
    (void)d_theta;

    motor_test.model_status = (int32_t)status;
    motor_test.model_valid = (uint8_t)(status == RM26_LEG_OK);
    if (motor_test.model_valid)
    {
        motor_test.active_q1 = pose.input_angle[0]; /* OE/thigh, 0x002 */
        motor_test.active_q2 = pose.input_angle[1]; /* OB-side input, 0x001 */
        motor_test.wheel_x = pose.wheel_x;
        motor_test.wheel_y = pose.wheel_y;
        motor_test.length = pose.length;
        motor_test.theta = pose.theta;
    }
    return motor_test.model_valid;
}

void motor_test_init(void)
{
    right_back_joint = get_joint_right_back_measure_point();
    right_ahead_joint = get_joint_right_ahead_measure_point();

    motor_test.model_status = (int32_t)rm26_leg_model_init(
        &right_leg_model,
        &g_rm26_leg_robot_parameters.right.linkage,
        &g_rm26_leg_robot_parameters.right.input[0],
        &g_rm26_leg_robot_parameters.right.input[1]);

    motor_test.timestamp_ms = HAL_GetTick();
    motor_test.state = MOTOR_TEST_READY;
    motor_test.online_back = 0U;
    motor_test.online_ahead = 0U;
    motor_test.online = 0U;
    motor_test.model_valid = 0U;
    motor_test.stand_complete = 0U;
    motor_test.inverse_status = (int32_t)RM26_LEG_ERR_UNCONFIGURED;
    motor_test.setpoint_status = (int32_t)RM26_LEG_ERR_UNCONFIGURED;
    motor_test_set_reference_targets();
    motor_test_clear_torque();
    motor_test_inited = 1U;
}

/* Zero-torque observation step for identifying the raw encoder values at the
 * CAD reference pose.  No IK, trajectory generation or position PID is run. */
void motor_test_zero_torque_step(void)
{
    if (!motor_test_inited)
    {
        motor_test_init();
    }

    motor_test.timestamp_ms = HAL_GetTick();
    motor_test_set_reference_targets();
    motor_test.stand_complete = 0U;
    motor_test.inverse_status = (int32_t)RM26_LEG_ERR_UNCONFIGURED;
    motor_test.setpoint_status = (int32_t)RM26_LEG_ERR_UNCONFIGURED;

    if (right_back_joint == NULL || right_ahead_joint == NULL)
    {
        motor_test.online_back = 0U;
        motor_test.online_ahead = 0U;
        motor_test.online = 0U;
        motor_test.model_valid = 0U;
        motor_test.model_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.state = MOTOR_TEST_READY;
        motor_test_clear_torque();
        return;
    }

    motor_test.online_back = motor_test_status_online(right_back_joint->Status);
    motor_test.online_ahead = motor_test_status_online(right_ahead_joint->Status);
    motor_test.online = (uint8_t)(motor_test.online_back
                                  && motor_test.online_ahead);

    /* Read both raw channels even when one motor is offline, so the serial
     * stream remains useful for diagnosing the missing feedback. */
    motor_test.q1 = right_back_joint->Position;
    motor_test.q2 = right_ahead_joint->Position;
    motor_test.dq1 = right_back_joint->Speed;
    motor_test.dq2 = right_ahead_joint->Speed;

    if (motor_test.online)
    {
        if (motor_test_read_and_solve())
        {
            motor_test.state = MOTOR_TEST_READY;
        }
        else
        {
            motor_test.state = MOTOR_TEST_FAULT;
        }
    }
    else
    {
        motor_test.model_valid = 0U;
        motor_test.model_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.state = MOTOR_TEST_READY;
    }

    /* Always enforce zero torque, including the offline/fault paths. */
    motor_test_clear_torque();
}

/* Compatibility entry points retained for existing task or project-file
 * references.  They now intentionally execute the zero-torque observer. */
void motor_test_virtual_leg_length_step(void)
{
    motor_test_zero_torque_step();
}

void motor_test_step(void)
{
    motor_test_zero_torque_step();
}

const motor_test_t *motor_test_get_measure_point(void)
{
    return &motor_test;
}
