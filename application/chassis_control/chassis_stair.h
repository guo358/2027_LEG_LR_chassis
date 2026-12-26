#ifndef CHASSIS_STAIR_H
#define CHASSIS_STAIR_H

#include "chassis_task.h"

/* Set to 1 only after validating contact thresholds and the support geometry. */
#ifndef CHASSIS_STAIR_DRIVE_ENABLE
#define CHASSIS_STAIR_DRIVE_ENABLE 0
#endif

typedef enum {
    STAIR_IDLE, STAIR_APPROACH, STAIR_CONTACT, STAIR_SUPPORT,
    STAIR_SWING, STAIR_RETRACT, STAIR_LAND, STAIR_RECOVER,
    STAIR_DONE, STAIR_FAULT
} stair_stage_t;
typedef enum {
    STAIR_OK, STAIR_CANCEL, STAIR_FEEDBACK, STAIR_LIMIT, STAIR_TRACKING,
    STAIR_TIMEOUT, STAIR_INVERSE, STAIR_TIMING, STAIR_RL_TRIP
} stair_fault_t;
typedef struct {
    stair_stage_t stage;
    stair_fault_t fault;
    uint32_t elapsed_ms;
    uint8_t drive_enabled, armed, contact, support, landed, step_cm;
    float confidence, speed_mps, pitch_down, left_angle, right_angle;
    float length_ref, angle_ref, lean_angle, land_angle;
    float forward_m, wheel_x_m, wheel_clearance_m, left_load, right_load;
} stair_diag_t;
extern volatile stair_diag_t g_stair;

typedef enum { STAIR_PASS, STAIR_POSITION, STAIR_INHIBIT } stair_output_t;
/* Chassis task only. Prepare before publishing the observation, apply after clearing outputs. */
stair_output_t chassis_stair_prepare(chassis_move_t *m, const TwoBoardControlGimbal_t *cmd,
                                     uint32_t now_ms);
void chassis_stair_apply(chassis_move_t *m);
#endif
