#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H
#include <stdint.h>
#include "chassis_input.h"
#include "chassis_task.h"
#include "INS_task.h"

typedef enum { CHASSIS_OWNER_SAFE, CHASSIS_OWNER_LQR, CHASSIS_OWNER_POSITION, CHASSIS_OWNER_BALANCE, CHASSIS_OWNER_RL } chassis_owner_t;
typedef struct {
    uint32_t sequence, tick;
    chassis_mode_e mode;
    chassis_state_e state;
    INS_data_t imu;
    float gravity[3];
    float q[4], dq[6]; /* LF LB RF RB, left wheel, right wheel; raw feedback */
    float foot_xy[4]; /* left x/y, right x/y, model coordinates in metres */
    float vx_command, wz_command, height_command;
    uint8_t left_model_valid, right_model_valid;
    uint8_t local_drive;
} chassis_state_snapshot_t;
typedef struct {
    uint32_t sequence, tick;
    chassis_input_source_t source;
    chassis_owner_t owner;
    chassis_mode_e mode;
    int16_t wheel_left, wheel_right;
    float joint[4]; /* joint1 right back, 2 right ahead, 3 left ahead, 4 left back */
} chassis_output_snapshot_t;
typedef struct {
    uint32_t iterations, period_last_ticks, period_min_ticks, period_max_ticks;
    uint32_t period_over_1_tick;
} chassis_control_timing_t;
extern volatile chassis_control_timing_t g_chassis_control_timing;
void chassis_control_cycle_begin(void);
void chassis_control_run(void (*legacy_control)(void));
void chassis_control_set_owner(chassis_owner_t owner);
void chassis_control_capture(const chassis_move_t *move);
void chassis_control_publish(const chassis_move_t *move);
uint8_t chassis_control_get_state(chassis_state_snapshot_t *out);
uint8_t chassis_control_get_output(chassis_output_snapshot_t *out);
#endif
