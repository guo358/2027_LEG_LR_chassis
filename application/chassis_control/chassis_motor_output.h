#ifndef CHASSIS_MOTOR_OUTPUT_H
#define CHASSIS_MOTOR_OUTPUT_H
#include "chassis_control.h"
/* Legacy command units: C620 current counts and DM torque command. */
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10U
typedef enum { CHASSIS_OUTPUT_OK, CHASSIS_OUTPUT_UNAVAILABLE, CHASSIS_OUTPUT_STALE, CHASSIS_OUTPUT_OFFLINE, CHASSIS_OUTPUT_DISABLED, CHASSIS_OUTPUT_NONFINITE } chassis_output_status_t;
chassis_output_status_t chassis_output_gate(const chassis_output_snapshot_t *in, uint32_t now, uint8_t devices_offline, uint8_t remote_offline, chassis_output_snapshot_t *out);
uint8_t chassis_motors_ready(void);
void chassis_motor_output_send(void);
chassis_output_status_t chassis_last_sent(chassis_output_snapshot_t *out);
extern volatile chassis_output_status_t g_chassis_output_status;
#endif
