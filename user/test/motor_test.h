//
// Created by GZX on 2026/12/13.
//

#ifndef BALANCED_INFANTRY_MOTOR_TEST_H
#define BALANCED_INFANTRY_MOTOR_TEST_H

#include <stdint.h>

typedef enum
{
    MOTOR_TEST_IDLE = 0,
    MOTOR_TEST_READY,
    MOTOR_TEST_MOVING,
    MOTOR_TEST_HOLDING,
    MOTOR_TEST_FAULT
} motor_test_state_e;

typedef struct
{
    uint32_t timestamp_ms;
    /* Raw encoder feedback remains CAN order: q1=0x001/back, q2=0x002/ahead. */
    float q1;
    float q2;
    float dq1;
    float dq2;
    /* Raw encoder targets: CAD-reference values in zero-torque mode, or
     * analytic-IK output-shaft targets in wheel-position mode. */
    float q1_set;
    float q2_set;
    float q1_target;
    float q2_target;
    /* Absolute model-input angles: active_q1=OE/thigh/0x002,
     * active_q2=OB-side input/0x001. */
    float active_q1;
    float active_q2;
    float active_q1_target;
    float active_q2_target;
    float torque_back;
    float torque_ahead;
    float wheel_x;
    float wheel_y;
    float length;
    float theta;
    int32_t model_status;
    int32_t inverse_status;    /* analytic IK result; no sampled-angle fallback */
    int32_t setpoint_status;   /* branch/geometry check for the next slew point */
    uint8_t online_back;       /* 0x001 */
    uint8_t online_ahead;      /* 0x002 */
    uint8_t online;
    uint8_t model_valid;
    uint8_t stand_complete;
    motor_test_state_e state;
} motor_test_t;

extern motor_test_t motor_test;

void motor_test_init(void);
void motor_test_zero_torque_step(void);
/* Analytic IK plus conservative joint-PD test for an arbitrary wheel target. */
void motor_test_wheel_position_step(float target_x_m, float target_y_m);
/* Smoothly sweep x from -0.10 m to +0.10 m and back while y=+0.15 m. */
void motor_test_wheel_x_sweep_step(void);
void motor_test_virtual_leg_length_step(void);
void motor_test_step(void);
const motor_test_t *motor_test_get_measure_point(void);


/* Left-leg zero-torque commissioning. Angles and speeds are raw motor
 * feedback (rad, rad/s); no encoder or torque sign is assumed. */
typedef struct {
    uint32_t timestamp_ms;
    float position_ahead, position_back;
    float speed_ahead, speed_back;
    float feedback_torque_ahead, feedback_torque_back;
    float zero_ahead, zero_back;
    float delta_ahead, delta_back;
    uint8_t status_ahead, status_back;
    uint8_t online_ahead, online_back;
    uint8_t zero_valid;
    /* Set to 1 in debugger at the desired reference pose; consumed once.
     * Result: 1 = captured, 2 = rejected (offline or moving). */
    uint8_t capture_request, capture_result;
} motor_test_left_t;

extern volatile motor_test_left_t motor_test_left;
void motor_test_left_zero_torque_step(void);

#endif //BALANCED_INFANTRY_MOTOR_TEST_H
