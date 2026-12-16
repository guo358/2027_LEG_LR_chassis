//
// Created by GZX on 2026/12/13.
//

#ifndef BALANCED_INFANTRY_MOTOR_TEST_H
#define BALANCED_INFANTRY_MOTOR_TEST_H

#include <stdint.h>

#define MOTOR_TEST_TARGET_HEIGHT_M  0.200f
#define MOTOR_TEST_TARGET_THETA_RAD 1.57079632679f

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
    float q1;
    float q2;
    float dq1;
    float dq2;
    float q1_set;
    float q2_set;
    float q1_target;
    float q2_target;
    float torque_back;
    float torque_ahead;
    float wheel_x;
    float wheel_y;
    float length;
    float theta;
    int32_t model_status;
    int32_t inverse_status;    /* analytic IK result; no sampled-angle fallback */
    int32_t setpoint_status;   /* branch/geometry check for the next slew point */
    uint8_t online;
    uint8_t model_valid;
    uint8_t stand_complete;
    motor_test_state_e state;
} motor_test_t;

extern motor_test_t motor_test;

void motor_test_init(void);
void motor_test_virtual_leg_length_step(void);
void motor_test_step(void);
const motor_test_t *motor_test_get_measure_point(void);

#endif //BALANCED_INFANTRY_MOTOR_TEST_H
