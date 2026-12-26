#ifndef CHASSIS_RL_CONTROLLER_H
#define CHASSIS_RL_CONTROLLER_H

#include <stdint.h>
#include "chassis_task.h"
#include "chassis_rl_stance.h"

/* 1 = route LOCAL (MID/UP), RL spin (UP/UP) and supported CAN modes to RL control.
 * 0 = retain legacy LQR control on those switches. */
#ifndef CHASSIS_RL_CONTROL_ENABLE
#define CHASSIS_RL_CONTROL_ENABLE 1
#endif

/* R14_3150 observation and action contracts in modol/wheel_leg_ai_delivery_R14_3150/02_interface. */
#define RL_LOCAL_MAX_VX_M_S        3.5f
#define RL_REST_ANGLE_RAD          (-0.32033f)
#define RL_LEG_ACTION_SCALE        0.5f
#define RL_JOINT_MIN_RAD           (-0.95f)
#define RL_JOINT_MAX_RAD           0.55f
#define RL_WHEEL_ACTION_SCALE      10.0f
#define RL_WHEEL_MAX_VEL_RADS      150.0f

/* R14_3150 ballistic jump parameters: standard 0.56 m (~0.498 s), high 0.64 m (~0.551 s), range [0.42, 0.72] m. */
#define RL_JUMP_CROUCH_HEIGHT_M    0.20f
#define RL_JUMP_CROUCH_DURATION_S  0.18f
#define RL_JUMP_PEAK_M             0.56f
#define RL_JUMP_COOLDOWN_MS        1000U

/* 1 = enable software torque clamps; 0 = disable software torque clamps
 * (only CAN/ESC protocol limits +/-54 Nm and +/-16384 apply). */
#ifndef RL_TORQUE_LIMIT_ENABLE
#define RL_TORQUE_LIMIT_ENABLE     0
#endif

/* 1 = trip on pitch/roll exceeding RL_MAX_*_RAD; 0 = disable tilt trip protection. */
#ifndef RL_TILT_PROTECT_ENABLE
#define RL_TILT_PROTECT_ENABLE     0
#endif

/* Deployed joint PD gains. R14_3150 simulation reference: Kp=60, Kd=2. */
#define RL_JOINT_KP                50.0f
#define RL_JOINT_KD                2.0f
#define RL_JOINT_MAX_TORQUE_NM     40.0f
#define RL_JOINT_SAFE_MIN_RAD      (-1.50f)
#define RL_JOINT_SAFE_MAX_RAD      (1.50f)

/* Smooth pre-RL joint homing parameters (Scheme A: enter RL from any joint pose). */
#define RL_RECOVER_KP                  15.0f
#define RL_RECOVER_KD                  1.0f
#define RL_RECOVER_MAX_TORQUE_NM       15.0f
#define RL_RECOVER_SLEW_RAD_S          1.5f
#define RL_RECOVER_RAMP_MS             200U
#define RL_RECOVER_DONE_TOL_RAD        0.25f
#define RL_RECOVER_DONE_VEL_RADS       1.0f
#define RL_RECOVER_HOLD_MS             100U
#define RL_WHEEL_KV                0.2f
#define RL_WHEEL_MAX_TORQUE_NM     ((float)Maxout_3508)

/* Wheel static friction feedforward compensation (applied along sign(w_des)).
 * Measure minimum breakaway current I_static on the robot, then compensate
 * 60%~75% of I_static (never >= 100% to avoid high-frequency limit cycles). */
#ifndef RL_WHEEL_STATIC_FF_ENABLE
#define RL_WHEEL_STATIC_FF_ENABLE       1
#endif
#ifndef RL_WHEEL_STATIC_CURRENT_A
#define RL_WHEEL_STATIC_CURRENT_A       0.40f
#endif
#ifndef RL_WHEEL_STATIC_FF_RATIO
#define RL_WHEEL_STATIC_FF_RATIO        0.65f
#endif
#ifndef RL_WHEEL_STATIC_DEADBAND_RADS
#define RL_WHEEL_STATIC_DEADBAND_RADS   0.15f
#endif
#define RL_RAMP_MS                 500U
#define RL_SPIN_REVERSE_RAD_S      1.0f
#define RL_SPIN_YAW_RAD_S          8.0f  /* policy +Z, counterclockwise from above */
#define RL_ACTION_MAX_AGE_TICKS    60U
#define RL_MAX_PITCH_RAD           0.45f
#define RL_MAX_ROLL_RAD            0.45f

/* Fault codes recorded in g_chassis_rl_ctrl.fault_code when tripped. */
#define RL_FAULT_NONE                  0U
#define RL_FAULT_MOTORS_OFFLINE        1U
#define RL_FAULT_IMU_INVALID           2U
#define RL_FAULT_TILT_EXCEEDED         3U
#define RL_FAULT_ACTION_STALE          4U
#define RL_FAULT_ACTION_NONFINITE      5U
#define RL_FAULT_OUTPUT_NONFINITE      6U
#define RL_FAULT_JOINT_OUT_OF_RANGE    7U

/* Shared observation/control joint and wheel mappings.
 * Policy joint order:
 *   [0] = left_front1  (left_crank  / OB) -> Joint_Left_Ahead  (0x003), snapshot idx 0
 *   [1] = left_rear1   (left_thigh  / OE) -> Joint_Left_Back   (0x004), snapshot idx 1
 *   [2] = right_front1 (right_crank / OB) -> Joint_Right_Back  (0x001), snapshot idx 3
 *   [3] = right_rear1  (right_thigh / OE) -> Joint_Right_Ahead (0x002), snapshot idx 2
 * Policy wheel order:
 *   [0] = left_wheel  (0x201), [1] = right_wheel (0x202). */
extern const float g_rl_joint_sign[4];
extern const float g_rl_joint_offset[4];
extern const float g_rl_joint_torque_sign[4];
extern const float g_rl_wheel_sign[2];
extern const uint8_t g_rl_snapshot_joint_idx[4];

typedef enum {
    RL_PHASE_WAIT = 0,
    RL_PHASE_RECOVER,
    RL_PHASE_ACTIVE,
    RL_PHASE_TRIP,
    RL_PHASE_RIGHTING
} rl_phase_t;

typedef struct {
    rl_phase_t phase;
    uint32_t fault_code;
    float ramp_scale;
    float q_target[4];
    float v_target[2];
    float joint_cmd[4];
    int16_t wheel_cmd[2];
    uint32_t boost_ticks; /* nonzero breakaway cycles since controller reset */
    float last_boost_nm;
} chassis_rl_ctrl_telemetry_t;

extern volatile chassis_rl_ctrl_telemetry_t g_chassis_rl_ctrl;

typedef struct {
    uint8_t stage;
    uint8_t blending;
    uint32_t stable_ms;
    uint32_t stalled_ms;
    uint32_t tuck_quiet_ms;
    uint8_t assist_count, assist_active;
    float wheel_mix, rollback_nm;
    float max_travel;
} chassis_righting_diag_t;

rl_phase_t chassis_rl_controller_phase(void);
void chassis_rl_controller_reset(void);
void chassis_rl_request_righting(void);
void chassis_rl_get_righting_diag(chassis_righting_diag_t *out);
#define RL_FAULT_RIGHTING_TIMEOUT 8U
#define RL_FAULT_RIGHTING_INVALID 9U
#define RL_FAULT_RIGHTING_STALLED 10U
#define RL_FAULT_RIGHTING_UNSTABLE 11U
float chassis_rl_spin_command(const chassis_move_t *move, int8_t direction);
void chassis_rl_controller_step(chassis_move_t *move);

#endif
