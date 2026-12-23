//
// Created by GZX on 2026/12/23.
//

#ifndef LR_SMALL_STOOL_MOTOR_TEST_H
#define LR_SMALL_STOOL_MOTOR_TEST_H

#include <stdint.h>

/* 1 = dedicated wheels-only bench build; 0 = normal chassis firmware. */
#define LR_WHEEL_CALIBRATION_ENABLE 0

void motor_test_forward_step(int16_t *left, int16_t *right);

#endif //LR_SMALL_STOOL_MOTOR_TEST_H
