#ifndef CHASSIS_LQR_CONTROLLER_H
#define CHASSIS_LQR_CONTROLLER_H
#include "chassis_task.h"
typedef struct {
    const TwoBoardControlGimbal_t *gimbal;
    const SuperCap_t *supercap;
    float x_set, dx_set, wheel_dx_limit, joint_dx_limit;
    float pitch_balance, confidence, liftoff_detected;
} chassis_lqr_context_t;
void chassis_lqr_step(chassis_move_t *move, chassis_lqr_context_t *ctx);
#endif
