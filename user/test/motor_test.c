#include "motor_test.h"

#include <math.h>

#include "CAN_receive.h"
#include "detect_task.h"
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"

/* This file contains the right-leg observation and wheel-position test modes. */
#define MOTOR_TEST_REFERENCE_Q1_RAD  (-0.453002f)
#define MOTOR_TEST_REFERENCE_Q2_RAD  (1.701571f)

/* Conservative test-only joint position loop.  Torque is in model/output
 * joint coordinates before rm26_leg_torque_command() applies the CAN sign. */
#define MOTOR_TEST_WHEEL_POSITION_KP         1.5f
#define MOTOR_TEST_WHEEL_POSITION_KD         0.08f
#define MOTOR_TEST_WHEEL_POSITION_TORQUE_MAX 1.2f
#define MOTOR_TEST_WHEEL_POSITION_Q_TOL      0.05f
#define MOTOR_TEST_WHEEL_POSITION_DQ_TOL     0.20f
#define MOTOR_TEST_WHEEL_POSITION_XY_TOL_M   0.005f

/* Smooth wheel-centre sweep test: one -10 cm -> +10 cm -> -10 cm cycle. */
#define MOTOR_TEST_WHEEL_X_SWEEP_HALF_RANGE_M 0.10f
#define MOTOR_TEST_WHEEL_X_SWEEP_Y_M          0.15f
#define MOTOR_TEST_WHEEL_X_SWEEP_PERIOD_MS    15000UL
#define MOTOR_TEST_TWO_PI                     6.28318530718f

motor_test_t motor_test;

static const Joint_Motor_t *right_back_joint;
static const Joint_Motor_t *right_ahead_joint;
static rm26_leg_model_t right_leg_model;
static uint8_t motor_test_inited;
static uint8_t motor_test_x_sweep_started;
static uint32_t motor_test_x_sweep_start_ms;

static float motor_test_clip(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static float motor_test_angle_error(float target, float current)
{
    float error = target - current;
    while (error > 3.14159265359f) error -= 6.28318530718f;
    while (error < -3.14159265359f) error += 6.28318530718f;
    return error;
}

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
    motor_test_x_sweep_started = 0U;
    motor_test_x_sweep_start_ms = 0U;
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

/*
 * Test the complete right-leg position chain:
 *
 *   target wheel (target_x_m, target_y_m)
 *       -> analytic closed-form IK
 *       -> raw output-shaft targets (model q1=0x002, q2=0x001)
 *       -> conservative joint-PD torque commands
 *
 * This is deliberately separate from the zero-torque observer.  It does not
 * use sampled calibration or the old Newton solver.  The current wheel pose
 * remains in motor_test.wheel_x/wheel_y for the USB telemetry.
 */
void motor_test_wheel_position_step(float target_x_m, float target_y_m)
{
    const float target_length =
        sqrtf(target_x_m * target_x_m + target_y_m * target_y_m);
    const float target_theta =
        atan2f(target_y_m, target_x_m);
    float target_q1;
    float target_q2;
    float target_dq1;
    float target_dq2;
    float current_q1;
    float current_q2;
    float current_dq1;
    float current_dq2;
    float torque_q1;
    float torque_q2;
    float wheel_error_x;
    float wheel_error_y;
    float wheel_error_m;
    rm26_leg_pose_t target_pose;
    float target_d_length;
    float target_d_theta;
    rm26_leg_status_e status;
    rm26_leg_status_e target_status;

    if (!motor_test_inited)
    {
        motor_test_init();
    }

    motor_test.timestamp_ms = HAL_GetTick();
    motor_test.q1_target = MOTOR_TEST_REFERENCE_Q1_RAD;
    motor_test.q2_target = MOTOR_TEST_REFERENCE_Q2_RAD;
    motor_test.stand_complete = 0U;

    if (!(target_x_m == target_x_m) || !(target_y_m == target_y_m)
        || target_length <= 0.0f)
    {
        motor_test.model_valid = 0U;
        motor_test.model_status = (int32_t)RM26_LEG_ERR_OUT_OF_RANGE;
        motor_test.inverse_status = (int32_t)RM26_LEG_ERR_OUT_OF_RANGE;
        motor_test.setpoint_status = (int32_t)RM26_LEG_ERR_OUT_OF_RANGE;
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    if (right_back_joint == NULL || right_ahead_joint == NULL)
    {
        motor_test.online_back = 0U;
        motor_test.online_ahead = 0U;
        motor_test.online = 0U;
        motor_test.model_valid = 0U;
        motor_test.model_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.inverse_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.setpoint_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    motor_test.online_back = motor_test_status_online(right_back_joint->Status);
    motor_test.online_ahead = motor_test_status_online(right_ahead_joint->Status);
    motor_test.online = (uint8_t)(motor_test.online_back
                                  && motor_test.online_ahead);

    if (!motor_test.online)
    {
        motor_test.model_valid = 0U;
        motor_test.model_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.inverse_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.setpoint_status = (int32_t)RM26_LEG_ERR_INVALID_CONFIG;
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    /* Read and solve the current pose before calculating the target torque. */
    if (!motor_test_read_and_solve())
    {
        motor_test.inverse_status = motor_test.model_status;
        motor_test.setpoint_status = motor_test.model_status;
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    current_q1 = right_ahead_joint->Position; /* model q1: OE / 0x002 */
    current_q2 = right_back_joint->Position;  /* model q2: OB / 0x001 */
    current_dq1 = right_ahead_joint->Speed;
    current_dq2 = right_back_joint->Speed;

    /* Inverse outputs are raw output-shaft encoder angles in model order. */
    status = rm26_leg_inverse(
        &right_leg_model,
        target_length,
        target_theta,
        current_q1,
        current_q2,
        &target_q1,
        &target_q2);
    motor_test.inverse_status = (int32_t)status;

    if (status != RM26_LEG_OK)
    {
        motor_test.setpoint_status = (int32_t)status;
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    /* Forward-check the selected IK result before sending any torque. */
    target_status = rm26_leg_solve(
        &right_leg_model,
        target_q1,
        target_q2,
        0.0f,
        0.0f,
        &target_pose,
        &target_d_length,
        &target_d_theta);
    (void)target_d_length;
    (void)target_d_theta;
    motor_test.setpoint_status = (int32_t)target_status;

    if (target_status != RM26_LEG_OK)
    {
        motor_test.state = MOTOR_TEST_FAULT;
        motor_test_clear_torque();
        return;
    }

    /* Telemetry keeps raw q1/q2 in CAN order: q1=0x001, q2=0x002. */
    motor_test.q1_target = target_q2;
    motor_test.q2_target = target_q1;
    motor_test.active_q1_target = target_pose.input_angle[0]; /* OE / 0x002 */
    motor_test.active_q2_target = target_pose.input_angle[1]; /* OB / 0x001 */

    torque_q1 = MOTOR_TEST_WHEEL_POSITION_KP
                * motor_test_angle_error(target_q1, current_q1)
                - MOTOR_TEST_WHEEL_POSITION_KD * current_dq1;
    torque_q2 = MOTOR_TEST_WHEEL_POSITION_KP
                * motor_test_angle_error(target_q2, current_q2)
                - MOTOR_TEST_WHEEL_POSITION_KD * current_dq2;
    torque_q1 = motor_test_clip(torque_q1,
                                MOTOR_TEST_WHEEL_POSITION_TORQUE_MAX);
    torque_q2 = motor_test_clip(torque_q2,
                                MOTOR_TEST_WHEEL_POSITION_TORQUE_MAX);

    /* Model order is q1=0x002 and q2=0x001; CAN order is reversed. */
    motor_test.torque_ahead =
        rm26_leg_torque_command(&right_leg_model, 0U, torque_q1);
    motor_test.torque_back =
        rm26_leg_torque_command(&right_leg_model, 1U, torque_q2);
    CAN_cmd_joint2(motor_test.torque_ahead);
    CAN_cmd_joint1(motor_test.torque_back);
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);

    wheel_error_x = motor_test.wheel_x - target_x_m;
    wheel_error_y = motor_test.wheel_y - target_y_m;
    wheel_error_m = sqrtf(wheel_error_x * wheel_error_x
                          + wheel_error_y * wheel_error_y);
    motor_test.stand_complete =
        (uint8_t)(fabsf(motor_test_angle_error(target_q1, current_q1))
                      < MOTOR_TEST_WHEEL_POSITION_Q_TOL
                  && fabsf(motor_test_angle_error(target_q2, current_q2))
                      < MOTOR_TEST_WHEEL_POSITION_Q_TOL
                  && fabsf(current_dq1) < MOTOR_TEST_WHEEL_POSITION_DQ_TOL
                  && fabsf(current_dq2) < MOTOR_TEST_WHEEL_POSITION_DQ_TOL
                  && wheel_error_m < MOTOR_TEST_WHEEL_POSITION_XY_TOL_M);
    motor_test.state = motor_test.stand_complete
                       ? MOTOR_TEST_HOLDING
                       : MOTOR_TEST_MOVING;
}

/*
 * Smoothly move the right wheel centre on the line y=+0.15 m:
 *
 *   t=0       : x=-0.10 m
 *   t=7.5 s   : x=+0.10 m
 *   t=15 s    : x=-0.10 m, then repeat forever
 *
 * x=-A*cos(2*pi*t/T) gives zero velocity at both endpoints and avoids a
 * sudden target reversal.  The position loop, torque limit and all safety
 * checks remain in motor_test_wheel_position_step().
 */
void motor_test_wheel_x_sweep_step(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ms;
    float phase;
    float target_x_m;

    if (!motor_test_inited)
    {
        motor_test_init();
    }

    now_ms = HAL_GetTick();
    if (!motor_test_x_sweep_started)
    {
        motor_test_x_sweep_start_ms = now_ms;
        motor_test_x_sweep_started = 1U;
    }

    elapsed_ms = now_ms - motor_test_x_sweep_start_ms;
    phase = (float)(elapsed_ms % MOTOR_TEST_WHEEL_X_SWEEP_PERIOD_MS)
            / (float)MOTOR_TEST_WHEEL_X_SWEEP_PERIOD_MS;
    target_x_m = -MOTOR_TEST_WHEEL_X_SWEEP_HALF_RANGE_M
                 * cosf(MOTOR_TEST_TWO_PI * phase);

    motor_test_wheel_position_step(
        target_x_m,
        MOTOR_TEST_WHEEL_X_SWEEP_Y_M);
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

/* Left-leg commissioning: +Z points out of the left side. Rotate each
 * joint manually about +Z and compare raw position before/after. A positive
 * raw delta identifies the encoder sign; it does not establish CAN torque
 * sign. No active torque pulse or persistent motor-zero command is sent.
 * Run exclusively from the test task, with the mechanism supported. */
volatile motor_test_left_t motor_test_left;

void motor_test_left_zero_torque_step(void)
{
    const Joint_Motor_t *ahead = get_joint_left_ahead_measure_point();
    const Joint_Motor_t *back = get_joint_left_back_measure_point();
    uint8_t valid_ahead, valid_back;

    /* Command only the two left joints; task mode must exclude other writers. */
    CAN_cmd_joint3(0.0f);
    CAN_cmd_joint4(0.0f);
    motor_test_left.timestamp_ms = HAL_GetTick();
    valid_ahead = (uint8_t)(ahead != NULL && ahead->Status == 1U
                             && !toe_is_error(CHASSIS_MOTOR5_TOE));
    valid_back = (uint8_t)(back != NULL && back->Status == 1U
                            && !toe_is_error(CHASSIS_MOTOR6_TOE));
    motor_test_left.online_ahead = valid_ahead;
    motor_test_left.online_back = valid_back;
    if (ahead != NULL) {
        motor_test_left.status_ahead = ahead->Status;
        motor_test_left.position_ahead = ahead->Position;
        motor_test_left.speed_ahead = ahead->Speed;
        motor_test_left.feedback_torque_ahead = ahead->Torque;
    }
    if (back != NULL) {
        motor_test_left.status_back = back->Status;
        motor_test_left.position_back = back->Position;
        motor_test_left.speed_back = back->Speed;
        motor_test_left.feedback_torque_back = back->Torque;
    }
    if (motor_test_left.capture_request != 0U) {
        motor_test_left.capture_request = 0U;
        if (valid_ahead && valid_back
            && isfinite(ahead->Position) && isfinite(back->Position)
            && isfinite(ahead->Speed) && isfinite(back->Speed)
            && fabsf(ahead->Speed) < 0.05f && fabsf(back->Speed) < 0.05f) {
            motor_test_left.zero_ahead = ahead->Position;
            motor_test_left.zero_back = back->Position;
            motor_test_left.zero_valid = 1U;
            motor_test_left.capture_result = 1U;
        } else {
            motor_test_left.capture_result = 2U;
        }
    }
    if (motor_test_left.zero_valid && ahead != NULL && back != NULL) {
        /* Unwrapped subtraction: do not cross the encoder range boundary. */
        motor_test_left.delta_ahead = ahead->Position - motor_test_left.zero_ahead;
        motor_test_left.delta_back = back->Position - motor_test_left.zero_back;
    }
}
