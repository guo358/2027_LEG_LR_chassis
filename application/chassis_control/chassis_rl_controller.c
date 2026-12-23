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

#define RL_TWO_PI_RAD 6.28318530718f

/* Policy joint order:
 *   [0] left_crank  (OB) -> Joint_Left_Ahead  (0x003), snapshot idx 0
 *   [1] left_thigh  (OE) -> Joint_Left_Back   (0x004), snapshot idx 1
 *   [2] right_crank (OB) -> Joint_Right_Back  (0x001), snapshot idx 3
 *   [3] right_thigh (OE) -> Joint_Right_Ahead (0x002), snapshot idx 2
 *
 * Offsets derived from rm26_leg_parameters.c CAD reference pose (q_RL = 0):
 *   offset[i] = -sign[i] * q_raw_ref[i]
 * Torque sign invariant:
 *   torque_sign[i] = p_i * joint_sign[i], where p_i = +1 for standard DM-J8009P
 *   (positive torque increases raw Position). Verify p_i on bench before closed-loop!
 * Wheel sign maps LR motor axes (left forward -, right forward +) to policy axis (both +). */
const uint8_t g_rl_snapshot_joint_idx[4] = { 0U, 1U, 3U, 2U };
const float g_rl_joint_sign[4]           = { +1.0f, +1.0f, -1.0f, -1.0f };
const float g_rl_joint_offset[4]         = { +1.482224f, +0.433166f, -0.453002f, +1.701571f };
const float g_rl_joint_torque_sign[4]    = { +1.0f, +1.0f, -1.0f, -1.0f };
const float g_rl_wheel_sign[2]           = { -1.0f, +1.0f };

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

#if RL_TILT_PROTECT_ENABLE
    if (fabsf(imu.angle_pitch) > RL_MAX_PITCH_RAD || fabsf(imu.angle_roll) > RL_MAX_ROLL_RAD) {
        latch_trip(RL_FAULT_TILT_EXCEEDED);
        return;
    }
#endif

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

    /* Policy order: [0]=L_crank(0x003), [1]=L_thigh(0x004),
     *               [2]=R_crank(0x001), [3]=R_thigh(0x002). */
    const float q_raw[4] = {
        move->Joint_Left_Ahead.chassis_motor_measure->Position,
        move->Joint_Left_Back.chassis_motor_measure->Position,
        move->Joint_Right_Back.chassis_motor_measure->Position,
        move->Joint_Right_Ahead.chassis_motor_measure->Position,
    };
    const float dq_raw[4] = {
        move->Joint_Left_Ahead.chassis_motor_measure->Speed,
        move->Joint_Left_Back.chassis_motor_measure->Speed,
        move->Joint_Right_Back.chassis_motor_measure->Speed,
        move->Joint_Right_Ahead.chassis_motor_measure->Speed,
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

#if RL_TORQUE_LIMIT_ENABLE
    const float joint_lim = ramp * RL_JOINT_MAX_TORQUE_NM;
#endif
    for (unsigned i = 0; i < 4U; ++i) {
        float raw = clampf(act.raw_action[i], -100.0f, 100.0f);
        q_target[i] = clampf(RL_REST_ANGLE_RAD + RL_LEG_ACTION_SCALE * raw,
                             RL_JOINT_MIN_RAD, RL_JOINT_MAX_RAD);
        float q_pol = remainderf(g_rl_joint_sign[i] * q_raw[i] + g_rl_joint_offset[i],
                                 RL_TWO_PI_RAD);
        float dq_pol = g_rl_joint_sign[i] * dq_raw[i];
        if (!isfinite(q_pol) || !isfinite(dq_pol) ||
            q_pol < RL_JOINT_SAFE_MIN_RAD || q_pol > RL_JOINT_SAFE_MAX_RAD) {
            latch_trip(RL_FAULT_JOINT_OUT_OF_RANGE);
            return;
        }
        float tau_pol = RL_JOINT_KP * (q_target[i] - q_pol) - RL_JOINT_KD * dq_pol;
#if RL_TORQUE_LIMIT_ENABLE
        tau_cmd[i] = g_rl_joint_torque_sign[i] * clampf(ramp * tau_pol, -joint_lim, joint_lim);
#else
        tau_cmd[i] = g_rl_joint_torque_sign[i] * (ramp * tau_pol);
#endif
        if (!isfinite(tau_cmd[i])) {
            latch_trip(RL_FAULT_OUTPUT_NONFINITE);
            return;
        }
    }

#if RL_TORQUE_LIMIT_ENABLE
    const float wheel_lim = ramp * RL_WHEEL_MAX_TORQUE_NM;
#endif
    for (unsigned j = 0; j < 2U; ++j) {
        float raw = clampf(act.raw_action[4U + j], -100.0f, 100.0f);
        v_target[j] = clampf(RL_WHEEL_ACTION_SCALE * raw,
                             -RL_WHEEL_MAX_VEL_RADS, RL_WHEEL_MAX_VEL_RADS);
        float dq_w = g_rl_wheel_sign[j] * w_raw[j];
        float tau_w = RL_WHEEL_KV * (v_target[j] - dq_w);
#if RL_TORQUE_LIMIT_ENABLE
        tau_w_cmd[j] = g_rl_wheel_sign[j] * clampf(ramp * tau_w, -wheel_lim, wheel_lim);
#else
        tau_w_cmd[j] = g_rl_wheel_sign[j] * (ramp * tau_w);
#endif
        float cur = tau_w_cmd[j] * LR_WHEEL_CURRENT_PER_NM;
        if (!isfinite(tau_w_cmd[j]) || !isfinite(cur)) {
            latch_trip(RL_FAULT_OUTPUT_NONFINITE);
            return;
        }
        cur = clampf(cur, -16384.0f, 16384.0f);
        current_cmd[j] = (int16_t)lroundf(cur);
    }

    /* Write back in matching policy-to-actuator order. */
    move->Joint_Left_Ahead.set_Tp  = tau_cmd[0];
    move->Joint_Left_Back.set_Tp   = tau_cmd[1];
    move->Joint_Right_Back.set_Tp  = tau_cmd[2];
    move->Joint_Right_Ahead.set_Tp = tau_cmd[3];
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
