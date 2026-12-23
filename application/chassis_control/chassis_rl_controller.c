#include "chassis_rl_controller.h"
#include "chassis_rl_shadow.h"
#include "chassis_motor_output.h"
#include "chassis_control.h"
#include "INS_task.h"
#include "wheel_drive.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

/* Shared policy mappings (LF, LB, RF, RB) and wheels (LW, RW).
 * Joint offset/sign remain current project defaults pending bench zero-point calibration.
 * Joint torque sign matches rm26_leg_parameters.c: left +1, right -1.
 * Wheel sign maps LR motor axes (left forward -, right forward +) to policy axis (both +). */
const float g_rl_joint_sign[4]        = { 1.0f,  1.0f,  1.0f,  1.0f};
const float g_rl_joint_offset[4]      = { 0.0f,  0.0f,  0.0f,  0.0f};
const float g_rl_joint_torque_sign[4] = { 1.0f,  1.0f, -1.0f, -1.0f};
const float g_rl_wheel_sign[2]        = {-1.0f,  1.0f};

static volatile rl_phase_t phase = RL_PHASE_WAIT;
static uint32_t active_start_tick;
volatile chassis_rl_ctrl_telemetry_t g_chassis_rl_ctrl;

static float clampf(float v, float lo, float hi)
{
    if (!isfinite(v)) return NAN;
    return v < lo ? lo : (v > hi ? hi : v);
}

static void latch_trip(uint32_t fault)
{
    phase = RL_PHASE_TRIP;
    g_chassis_rl_ctrl.phase = RL_PHASE_TRIP;
    g_chassis_rl_ctrl.fault_code = fault;
    g_chassis_rl_ctrl.ramp_scale = 0.0f;
}

rl_phase_t chassis_rl_controller_phase(void)
{
    return phase;
}

void chassis_rl_controller_reset(void)
{
    phase = RL_PHASE_WAIT;
    active_start_tick = 0U;
    taskENTER_CRITICAL();
    memset((void *)&g_chassis_rl_ctrl, 0, sizeof(g_chassis_rl_ctrl));
    taskEXIT_CRITICAL();
    chassis_rl_shadow_reset_history();
}

/* Caller clears all six motor outputs before calling this function. */
void chassis_rl_controller_step(chassis_move_t *move)
{
    if (!move || phase == RL_PHASE_TRIP) {
        return;
    }

    if (!chassis_motors_ready()) {
        if (phase == RL_PHASE_ACTIVE) latch_trip(RL_FAULT_MOTORS_OFFLINE);
        return;
    }

    INS_data_t imu;
    if (!INS_balance_read(&imu) || !isfinite(imu.angle_pitch) || !isfinite(imu.angle_roll)) {
        if (phase == RL_PHASE_ACTIVE) latch_trip(RL_FAULT_IMU_INVALID);
        return;
    }

    if (fabsf(imu.angle_pitch) > RL_MAX_PITCH_RAD || fabsf(imu.angle_roll) > RL_MAX_ROLL_RAD) {
        latch_trip(RL_FAULT_TILT_EXCEEDED);
        return;
    }

    uint32_t now = (uint32_t)xTaskGetTickCount();
    chassis_rl_action_t act;
    if (!chassis_rl_shadow_get_action(&act) || !act.init_ok || !act.reference_ok ||
        (uint32_t)(now - act.tick) > RL_ACTION_MAX_AGE_TICKS) {
        if (phase == RL_PHASE_ACTIVE) latch_trip(RL_FAULT_ACTION_STALE);
        return;
    }

    for (unsigned i = 0; i < 6U; ++i) {
        if (!isfinite(act.raw_action[i])) {
            latch_trip(RL_FAULT_ACTION_NONFINITE);
            return;
        }
    }

    if (phase == RL_PHASE_WAIT) {
        active_start_tick = now;
        phase = RL_PHASE_ACTIVE;
    }

    uint32_t elapsed = (uint32_t)(now - active_start_tick);
    float ramp = elapsed < RL_RAMP_MS ? ((float)elapsed / (float)RL_RAMP_MS) : 1.0f;

    /* Policy order: LF, LB, RF, RB. */
    const float q_raw[4] = {
        move->Joint_Left_Ahead.chassis_motor_measure->Position,
        move->Joint_Left_Back.chassis_motor_measure->Position,
        move->Joint_Right_Ahead.chassis_motor_measure->Position,
        move->Joint_Right_Back.chassis_motor_measure->Position,
    };
    const float dq_raw[4] = {
        move->Joint_Left_Ahead.chassis_motor_measure->Speed,
        move->Joint_Left_Back.chassis_motor_measure->Speed,
        move->Joint_Right_Ahead.chassis_motor_measure->Speed,
        move->Joint_Right_Back.chassis_motor_measure->Speed,
    };
    const float w_raw[2] = {
        move->Wheel_Left.chassis_motor_measure->speed_rads,
        move->Wheel_Right.chassis_motor_measure->speed_rads,
    };

    float q_target[4];
    float v_target[2];
    float tau_cmd[4];
    float tau_w_cmd[2];
    int16_t current_cmd[2];

    const float joint_lim = ramp * RL_JOINT_MAX_TORQUE_NM;
    for (unsigned i = 0; i < 4U; ++i) {
        float raw = clampf(act.raw_action[i], -100.0f, 100.0f);
        q_target[i] = clampf(RL_REST_ANGLE_RAD + RL_LEG_ACTION_SCALE * raw,
                             RL_JOINT_MIN_RAD, RL_JOINT_MAX_RAD);
        float q_pol = g_rl_joint_sign[i] * q_raw[i] + g_rl_joint_offset[i];
        float dq_pol = g_rl_joint_sign[i] * dq_raw[i];
        float tau_pol = RL_JOINT_KP * (q_target[i] - q_pol) - RL_JOINT_KD * dq_pol;
        tau_cmd[i] = g_rl_joint_torque_sign[i] * clampf(ramp * tau_pol, -joint_lim, joint_lim);
        if (!isfinite(tau_cmd[i])) {
            latch_trip(RL_FAULT_OUTPUT_NONFINITE);
            return;
        }
    }

    const float wheel_lim = ramp * RL_WHEEL_MAX_TORQUE_NM;
    for (unsigned j = 0; j < 2U; ++j) {
        float raw = clampf(act.raw_action[4U + j], -100.0f, 100.0f);
        v_target[j] = clampf(RL_WHEEL_ACTION_SCALE * raw,
                             -RL_WHEEL_MAX_VEL_RADS, RL_WHEEL_MAX_VEL_RADS);
        float dq_w = g_rl_wheel_sign[j] * w_raw[j];
        float tau_w = RL_WHEEL_KV * (v_target[j] - dq_w);
        tau_w_cmd[j] = g_rl_wheel_sign[j] * clampf(ramp * tau_w, -wheel_lim, wheel_lim);
        float cur = tau_w_cmd[j] * LR_WHEEL_CURRENT_PER_NM;
        if (!isfinite(tau_w_cmd[j]) || !isfinite(cur)) {
            latch_trip(RL_FAULT_OUTPUT_NONFINITE);
            return;
        }
        cur = clampf(cur, -16384.0f, 16384.0f);
        current_cmd[j] = (int16_t)lroundf(cur);
    }

    move->Joint_Left_Ahead.set_Tp  = tau_cmd[0];
    move->Joint_Left_Back.set_Tp   = tau_cmd[1];
    move->Joint_Right_Ahead.set_Tp = tau_cmd[2];
    move->Joint_Right_Back.set_Tp  = tau_cmd[3];
    move->Wheel_Left.Tp            = tau_w_cmd[0];
    move->Wheel_Right.Tp           = tau_w_cmd[1];
    move->Wheel_Left.set_current   = current_cmd[0];
    move->Wheel_Right.set_current  = current_cmd[1];
    chassis_control_set_owner(CHASSIS_OWNER_RL);

    g_chassis_rl_ctrl.phase = phase;
    g_chassis_rl_ctrl.fault_code = RL_FAULT_NONE;
    g_chassis_rl_ctrl.ramp_scale = ramp;
    for (unsigned i = 0; i < 4U; ++i) {
        g_chassis_rl_ctrl.q_target[i] = q_target[i];
        g_chassis_rl_ctrl.joint_cmd[i] = tau_cmd[i];
    }
    for (unsigned j = 0; j < 2U; ++j) {
        g_chassis_rl_ctrl.v_target[j] = v_target[j];
        g_chassis_rl_ctrl.wheel_cmd[j] = current_cmd[j];
    }
}
