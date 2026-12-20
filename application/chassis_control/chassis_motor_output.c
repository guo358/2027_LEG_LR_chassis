#include "chassis_motor_output.h"
#include "detect_task.h"
#include "CAN_receive.h"
#include "user_lib.h"
#include "FreeRTOS.h"
#include "task.h"
volatile chassis_output_status_t g_chassis_output_status;
void chassis_motor_output_send(void)
{
    chassis_output_snapshot_t requested = {0}, sent = {0};
    uint8_t offline = toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE) || toe_is_error(CHASSIS_MOTOR3_TOE) || toe_is_error(CHASSIS_MOTOR4_TOE) || toe_is_error(CHASSIS_MOTOR5_TOE) || toe_is_error(CHASSIS_MOTOR6_TOE);
    /* A fresh CAN frame does not imply the DM drive is enabled. */
    offline = offline || get_joint_right_back_measure_point()->Status != 1U
        || get_joint_right_ahead_measure_point()->Status != 1U
        || get_joint_left_ahead_measure_point()->Status != 1U
        || get_joint_left_back_measure_point()->Status != 1U;
    (void)chassis_control_get_output(&requested);
    g_chassis_output_status = chassis_output_gate(&requested, (uint32_t)xTaskGetTickCount(), offline, toe_is_error(DBUS_TOE), &sent);
    CAN_cmd_wheel_left(sent.wheel_left);
    CAN_cmd_wheel_right(sent.wheel_right);
    CAN_cmd_joint1(sent.joint[0]);
    CAN_cmd_joint3(sent.joint[2]);
    My_delay_us(200);
    CAN_cmd_joint2(sent.joint[1]);
    CAN_cmd_joint4(sent.joint[3]);
}
