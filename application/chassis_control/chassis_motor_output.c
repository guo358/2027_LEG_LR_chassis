#include "chassis_motor_output.h"
#include "wheel_drive.h"
#include "../../user/Small_Stool_test/motor_test.h"
#include "detect_task.h"
#include "CAN_receive.h"
#include "user_lib.h"
#include "FreeRTOS.h"
#include "task.h"
volatile chassis_output_status_t g_chassis_output_status = CHASSIS_OUTPUT_UNAVAILABLE;
static chassis_output_snapshot_t last_sent;

chassis_output_status_t chassis_last_sent(chassis_output_snapshot_t *out)
{
    taskENTER_CRITICAL();
    *out = last_sent;
    chassis_output_status_t status = g_chassis_output_status;
    taskEXIT_CRITICAL();
    return status;
}

uint8_t chassis_motors_ready(void)
{
    uint8_t offline = toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE) || toe_is_error(CHASSIS_MOTOR3_TOE) || toe_is_error(CHASSIS_MOTOR4_TOE) || toe_is_error(CHASSIS_MOTOR5_TOE) || toe_is_error(CHASSIS_MOTOR6_TOE);
    /* A fresh CAN frame does not imply the DM drive is enabled. */
    offline = offline || get_joint_right_back_measure_point()->Status != 1U
        || get_joint_right_ahead_measure_point()->Status != 1U
        || get_joint_left_ahead_measure_point()->Status != 1U
        || get_joint_left_back_measure_point()->Status != 1U;
    return !offline;
}

void chassis_motor_output_send(void)
{
    chassis_output_snapshot_t sent = {0};
#if LR_WHEEL_CALIBRATION_ENABLE
    /* Dedicated bench firmware. No chassis or joint commands are forwarded. */
    motor_test_forward_step(&sent.wheel_left, &sent.wheel_right);
    chassis_output_status_t status = (sent.wheel_left || sent.wheel_right)
        ? CHASSIS_OUTPUT_OK : CHASSIS_OUTPUT_DISABLED;
#else
    chassis_output_snapshot_t requested = {0};
    chassis_input_status_t input;
    uint8_t offline = !chassis_motors_ready();
    (void)chassis_control_get_output(&requested);
    chassis_input_status(&input);
    /* Explicit zero-force switch positions override even a previous hold snapshot. */
    uint8_t blocked = requested.source == CHASSIS_INPUT_OFF ||
                      (input.online && (input.left == RC_SW_DOWN ||
                       (input.left == RC_SW_MID && input.right == RC_SW_MID))) ||
                      requested.source != input.source;
    chassis_output_status_t status = chassis_output_gate(&requested, (uint32_t)xTaskGetTickCount(),
                                                 offline, blocked, &sent);
#endif
    sent.wheel_left *= LR_WHEEL_LEFT_POLARITY;
    sent.wheel_right *= LR_WHEEL_RIGHT_POLARITY;
    CAN_cmd_wheel_left(sent.wheel_left);
    CAN_cmd_wheel_right(sent.wheel_right);
    CAN_cmd_joint1(sent.joint[0]);
    CAN_cmd_joint3(sent.joint[2]);
    My_delay_us(200);
    CAN_cmd_joint2(sent.joint[1]);
    CAN_cmd_joint4(sent.joint[3]);
    taskENTER_CRITICAL();
    last_sent = sent;
    last_sent.tick = xTaskGetTickCount();
    g_chassis_output_status = status;
    taskEXIT_CRITICAL();
}
