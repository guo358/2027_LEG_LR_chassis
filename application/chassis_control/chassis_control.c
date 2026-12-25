#include "chassis_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static chassis_state_snapshot_t state_snapshot;
static chassis_output_snapshot_t output_snapshot;
static uint32_t state_sequence, output_sequence;
static chassis_owner_t executed_owner = CHASSIS_OWNER_SAFE;
volatile chassis_control_timing_t g_chassis_control_timing;
void chassis_control_cycle_begin(void)
{
    static TickType_t last;
    static uint8_t started;
    TickType_t now = xTaskGetTickCount();
    if (started) {
        uint32_t dt = (uint32_t)(now - last);
        g_chassis_control_timing.period_last_ticks = dt;
        if (!g_chassis_control_timing.iterations || dt < g_chassis_control_timing.period_min_ticks)
            g_chassis_control_timing.period_min_ticks = dt;
        if (dt > g_chassis_control_timing.period_max_ticks) g_chassis_control_timing.period_max_ticks = dt;
        if (dt > 1U) g_chassis_control_timing.period_over_1_tick++;
        g_chassis_control_timing.iterations++;
    }
    last = now; started = 1U;
}
extern float INS_projected_gravity[3];

/* Stage 1: the existing LQR/position state machine is the sole controller. */
void chassis_control_run(void (*legacy_control)(void))
{
    executed_owner = CHASSIS_OWNER_SAFE;
    if (legacy_control) legacy_control();
}
void chassis_control_set_owner(chassis_owner_t owner)
{
    executed_owner = owner;
}
void chassis_control_capture(const chassis_move_t *m)
{
    chassis_state_snapshot_t s = {0};
    taskENTER_CRITICAL();
    s.tick = (uint32_t)xTaskGetTickCount();
    s.mode = m->chassis_mode; s.state = m->chassis_state;
    s.imu = INS_data;
    memcpy(s.gravity, INS_projected_gravity, sizeof(s.gravity));
    s.q[0] = m->Joint_Left_Ahead.chassis_motor_measure->Position;
    s.q[1] = m->Joint_Left_Back.chassis_motor_measure->Position;
    s.q[2] = m->Joint_Right_Ahead.chassis_motor_measure->Position;
    s.q[3] = m->Joint_Right_Back.chassis_motor_measure->Position;
    s.dq[0] = m->Joint_Left_Ahead.chassis_motor_measure->Speed;
    s.dq[1] = m->Joint_Left_Back.chassis_motor_measure->Speed;
    s.dq[2] = m->Joint_Right_Ahead.chassis_motor_measure->Speed;
    s.dq[3] = m->Joint_Right_Back.chassis_motor_measure->Speed;
    s.dq[4] = m->Wheel_Left.chassis_motor_measure->speed_rads;
    s.dq[5] = m->Wheel_Right.chassis_motor_measure->speed_rads;
    s.vx_command = m->vx_set; s.wz_command = m->wz_set;
    s.local_drive = chassis_selected_source == CHASSIS_INPUT_LOCAL;
    s.height_command = m->L_set;
    s.foot_xy[0] = m->Left_Leg.model_pose.wheel_x;
    s.foot_xy[1] = m->Left_Leg.model_pose.wheel_y;
    s.foot_xy[2] = m->Right_Leg.model_pose.wheel_x;
    s.foot_xy[3] = m->Right_Leg.model_pose.wheel_y;
    s.left_model_valid = m->Left_Leg.model_valid;
    s.right_model_valid = m->Right_Leg.model_valid;
    s.sequence = ++state_sequence;
    state_snapshot = s;
    taskEXIT_CRITICAL();
}
void chassis_control_publish(const chassis_move_t *m)
{
    chassis_output_snapshot_t o;
    memset(&o, 0, sizeof(o));
    o.tick = (uint32_t)xTaskGetTickCount(); o.mode = m->chassis_mode;
    o.source = chassis_selected_source;
    o.owner = executed_owner;
    o.wheel_left = m->Wheel_Left.set_current; o.wheel_right = m->Wheel_Right.set_current;
    o.joint[0] = m->Joint_Right_Back.set_Tp; o.joint[1] = m->Joint_Right_Ahead.set_Tp;
    o.joint[2] = m->Joint_Left_Ahead.set_Tp; o.joint[3] = m->Joint_Left_Back.set_Tp;
    taskENTER_CRITICAL();
    o.sequence = ++output_sequence; output_snapshot = o;
    taskEXIT_CRITICAL();
}
uint8_t chassis_control_get_state(chassis_state_snapshot_t *out)
{
    if (!out) return 0;
    taskENTER_CRITICAL(); *out = state_snapshot; taskEXIT_CRITICAL();
    return out->sequence != 0;
}
uint8_t chassis_control_get_output(chassis_output_snapshot_t *out)
{
    if (!out) return 0;
    taskENTER_CRITICAL(); *out = output_snapshot; taskEXIT_CRITICAL();
    return out->sequence != 0;
}
