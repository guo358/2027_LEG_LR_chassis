#ifndef CHASSIS_RL_CONTROLLER_H
#define CHASSIS_RL_CONTROLLER_H

#include <stdint.h>
#include "chassis_task.h"

/* 1 = route LOCAL (Left=MID, Right=UP) and supported CAN modes to RL control.
 * 0 = retain legacy LQR control on those switches. */
#ifndef CHASSIS_RL_CONTROL_ENABLE
#define CHASSIS_RL_CONTROL_ENABLE 1
#endif

/* Policy contract defaults (from modol/wheel_leg_ai_delivery/04_simulation/simulation_assets/sim2sim_core.py). */
#define RL_REST_ANGLE_RAD          (-0.32033f)
#define RL_LEG_ACTION_SCALE        0.5f
#define RL_JOINT_MIN_RAD           (-0.95f)
#define RL_JOINT_MAX_RAD           0.55f
#define RL_WHEEL_ACTION_SCALE      10.0f
#define RL_WHEEL_MAX_VEL_RADS      150.0f
#define RL_DEFAULT_HEIGHT_M        0.265f

/* Conservative startup actuator loop gains and safety limits.
 * Simulation reference: leg Kp=60, Kd=2, max=40 Nm; wheel Kv=0.2, stall=5.5 Nm. */
#define RL_JOINT_KP                20.0f
#define RL_JOINT_KD                1.0f
#define RL_JOINT_MAX_TORQUE_NM     12.0f
#define RL_WHEEL_KV                0.2f
#define RL_WHEEL_MAX_TORQUE_NM     ((float)Maxout_3508)
#define RL_RAMP_MS                 500U
#define RL_ACTION_MAX_AGE_TICKS    60U
#define RL_MAX_PITCH_RAD           0.45f
#define RL_MAX_ROLL_RAD            0.45f

/* Fault codes recorded in g_chassis_rl_ctrl.fault_code when tripped. */
#define RL_FAULT_NONE              0U
#define RL_FAULT_MOTORS_OFFLINE    1U
#define RL_FAULT_IMU_INVALID       2U
#define RL_FAULT_TILT_EXCEEDED     3U
#define RL_FAULT_ACTION_STALE      4U
#define RL_FAULT_ACTION_NONFINITE  5U
#define RL_FAULT_OUTPUT_NONFINITE  6U

/* Shared observation/control joint and wheel mappings.
 * Policy joint order: [0]=LF (0x003), [1]=LB (0x004), [2]=RF (0x002), [3]=RB (0x001).
 * Policy wheel order: [0]=LW (0x201), [1]=RW (0x202). */
extern const float g_rl_joint_sign[4];
extern const float g_rl_joint_offset[4];
extern const float g_rl_joint_torque_sign[4];
extern const float g_rl_wheel_sign[2];

typedef enum {
    RL_PHASE_WAIT = 0,
    RL_PHASE_ACTIVE,
    RL_PHASE_TRIP
} rl_phase_t;

typedef struct {
    rl_phase_t phase;
    uint32_t fault_code;
    float ramp_scale;
    float q_target[4];
    float v_target[2];
    float joint_cmd[4];
    int16_t wheel_cmd[2];
} chassis_rl_ctrl_telemetry_t;

extern volatile chassis_rl_ctrl_telemetry_t g_chassis_rl_ctrl;

rl_phase_t chassis_rl_controller_phase(void);
void chassis_rl_controller_reset(void);
void chassis_rl_controller_step(chassis_move_t *move);

#endif
