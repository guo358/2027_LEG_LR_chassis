//
// Created by GZX on 2026/12/23.
//

#include "motor_test.h"
#include "chassis_input.h"
#include "detect_task.h"

#define TEST_CURRENT  800  /* C620 counts, about 0.98 A */
#define TEST_RAMP_MS  150U
#define TEST_PULSE_MS 800U
#define TEST_RPM_MAX  600  /* motor shaft rpm, before the 15.76 gearbox */

/* Only call from the single CAN output task, with the wheels off the ground.
 * LOCAL = left switch middle, right switch up. Centre CH1 before each pulse.
 * Logical LR currents; chassis_motor_output_send applies polarity once. */
void motor_test_forward_step(int16_t *left, int16_t *right)
{
    static enum { WAIT_CENTER, ARMED, PULSE } phase;
    static uint32_t start_ms, last_ms;
    chassis_input_status_t rc;
    chassis_input_status(&rc);
    *left = *right = 0;

    uint32_t gap = rc.ms - last_ms;
    last_ms = rc.ms;
    if (!rc.online || rc.source != CHASSIS_INPUT_LOCAL || gap > 10U ||
        toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE)) {
        phase = WAIT_CENTER;
        return;
    }
    int rpm_l = get_wheel_left_measure_point()->speed_rpm;
    int rpm_r = get_wheel_right_measure_point()->speed_rpm;
    if (rpm_l >= TEST_RPM_MAX || rpm_l <= -TEST_RPM_MAX ||
        rpm_r >= TEST_RPM_MAX || rpm_r <= -TEST_RPM_MAX) {
        phase = WAIT_CENTER;
        return;
    }
    if (rc.right_y >= -30 && rc.right_y <= 30) {
        phase = ARMED;
        return;
    }
    if (rc.right_y < 0 || (phase == PULSE && rc.right_y < 300)) {
        phase = WAIT_CENTER;
        return;
    }
    if (phase == ARMED && rc.right_y >= 300) {
        start_ms = rc.ms;
        phase = PULSE;
    }
    if (phase != PULSE) return;
    uint32_t elapsed = rc.ms - start_ms;
    if (elapsed >= TEST_PULSE_MS) {
        phase = WAIT_CENTER;
        return;
    }
    int16_t current = elapsed < TEST_RAMP_MS
        ? (int16_t)(TEST_CURRENT * elapsed / TEST_RAMP_MS) : TEST_CURRENT;
    *left = -current;  /* FDCAN1, ID 1 (0x201) */
    *right = current;  /* FDCAN2, ID 2 (0x202) */
}
