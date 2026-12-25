#include "chassis_rl_controller.h"
#include "chassis_rl_shadow.h"
#include "chassis_righting.h"

extern float INS_projected_gravity[3];
#define RIGHTING_BLEND_MS 120U
static righting_state_t righting;
static uint32_t history_tick;
static uint8_t blending;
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
static int8_t active_spin_direction;
static uint32_t recover_start_tick;
static uint32_t recover_ready_ms;
static uint8_t handoff_pending;
static float recover_ref[4];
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
    memset(&righting, 0, sizeof(righting));
    blending = 0U;
    active_start_tick = 0U;
    active_spin_direction = 0;
    recover_start_tick = 0U;
    recover_ready_ms = 0U;
    handoff_pending = 0U;
    memset(recover_ref, 0, sizeof(recover_ref));
    taskENTER_CRITICAL();
    memset((void *)&g_chassis_rl_ctrl, 0, sizeof(g_chassis_rl_ctrl));
    taskEXIT_CRITICAL();
    chassis_rl_shadow_reset_history();
}

void chassis_rl_request_righting(void)
{
    chassis_rl_controller_reset();
    phase = RL_PHASE_RIGHTING;
    g_chassis_rl_ctrl.phase = phase;
}

void chassis_rl_get_righting_diag(chassis_righting_diag_t *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    float max_travel = 0.0f;
    for (unsigned i = 0; i < 4U; ++i) {
        if (righting.travel[i] > max_travel) max_travel = righting.travel[i];
    }
    out->stage = righting.stage;
    out->blending = blending;
    out->stable_ms = righting.stable_ms;
    out->stalled_ms = righting.stalled_ms;
    out->tuck_quiet_ms = righting.tuck_quiet_ms;
    out->assist_count = righting.assist_count;
    out->assist_active = righting.assist_active;
    out->wheel_mix = righting.wheel_mix;
    out->rollback_nm = righting.rollback_nm;
    out->max_travel = max_travel;
    taskEXIT_CRITICAL();
}

/* Request full yaw on the first active RL snapshot. Motor torque still
 * follows the common RL ramp and output gate. */
float chassis_rl_spin_command(const chassis_move_t *move, int8_t direction)
{
    INS_data_t imu;
    if (phase != RL_PHASE_ACTIVE || !chassis_motors_ready() || !INS_balance_read(&imu) ||
        !move->Left_Leg.model_valid || !move->Right_Leg.model_valid ||
        !isfinite(imu.angle_pitch) || !isfinite(imu.angle_roll) ||
        !isfinite(imu.wx) || !isfinite(imu.wy) || !isfinite(imu.wz) ||
        !isfinite(move->Left_Leg.leg_L) || !isfinite(move->Right_Leg.leg_L) ||
        !isfinite(move->Wheel_Left.chassis_motor_measure->speed_rads) ||
        !isfinite(move->Wheel_Right.chassis_motor_measure->speed_rads)) {
        return 0.0f;
    }
    if (direction != 1 && direction != -1) return 0.0f;
    /* Keep balancing with zero yaw command until the previous spin slows. */
    if (active_spin_direction && active_spin_direction != direction &&
        fabsf(imu.wz) > RL_SPIN_REVERSE_RAD_S) return 0.0f;
    active_spin_direction = direction;
    return direction * RL_SPIN_YAW_RAD_S;
}

/* Static friction feedforward in policy axis (Nm) along sign(w_des).
 * Compensates 60%~75% of measured breakaway current I_static when |w_des|
 * exceeds a small deadband; ratio is capped strictly below 100% to avoid
 * high-frequency self-oscillation. */
static float wheel_static_friction_ff_nm(float w_des)
{
#if RL_WHEEL_STATIC_FF_ENABLE
    if (!isfinite(w_des) || fabsf(w_des) <= RL_WHEEL_STATIC_DEADBAND_RADS) {
        return 0.0f;
    }
    float ratio = clampf(RL_WHEEL_STATIC_FF_RATIO, 0.0f, 0.90f);
    float i_ff_a = fmaxf(0.0f, RL_WHEEL_STATIC_CURRENT_A) * ratio;
    float tau_ff = i_ff_a * (16384.0f / 20.0f) * LR_WHEEL_NM_PER_COUNT;
    return (w_des > 0.0f) ? tau_ff : -tau_ff;
#else
    (void)w_des;
    return 0.0f;
#endif
}

/* Both torques are in policy axes. Add an equal increment only when both
 * wheels already push with the stick. Never amplify braking or yaw. */
static float breakaway_nm(const chassis_move_t *move, const chassis_rl_action_t *act,
                          uint32_t now, const float wheel[2], const float torque[2])
{
    if (act->start_vx == 0.f || phase != RL_PHASE_ACTIVE ||
        chassis_selected_source != CHASSIS_INPUT_LOCAL ||
        now - act->obs_tick > 25U || move->wz_set != 0.f ||
        !(move->vx_set * act->start_vx > 0.f) ||
        fabsf(move->vx_set) < 0.025f || fabsf(move->vx_set) > 0.35f ||
        fabsf(wheel[0] * WheelRadius) >= 0.045f ||
        fabsf(wheel[1] * WheelRadius) >= 0.045f)
        return 0.f;

    float dir = act->start_vx > 0.f ? 1.f : -1.f;
    float common = fminf(dir * torque[0], dir * torque[1]);
    float headroom = RL_WHEEL_MAX_TORQUE_NM - fmaxf(fabsf(torque[0]), fabsf(torque[1]));
    if (common <= 0.f || headroom <= 0.f) return 0.f;
    return dir * fminf(0.20f * common, fminf(0.08f, headroom));
}

/* Caller clears all six motor outputs before calling this function. */
void chassis_rl_controller_step(chassis_move_t *move)
{
    if (!move || phase == RL_PHASE_TRIP) {
        return;
    }

    if (!chassis_motors_ready()) {
        if (phase != RL_PHASE_WAIT) latch_trip(RL_FAULT_MOTORS_OFFLINE);
        return;
    }

    INS_data_t imu;
    float gravity[3];
    taskENTER_CRITICAL();
    uint8_t imu_ok = INS_balance_read(&imu);
    memcpy(gravity, INS_projected_gravity, sizeof(gravity));
    taskEXIT_CRITICAL();
    if (!imu_ok || !isfinite(imu.angle_pitch) || !isfinite(imu.angle_roll)) {
        if (phase != RL_PHASE_WAIT) latch_trip(RL_FAULT_IMU_INVALID);
        return;
    }

#if RL_TILT_PROTECT_ENABLE
    if (phase != RL_PHASE_RIGHTING && (fabsf(imu.angle_pitch) > RL_MAX_PITCH_RAD || fabsf(imu.angle_roll) > RL_MAX_ROLL_RAD)) {
        latch_trip(RL_FAULT_TILT_EXCEEDED);
        return;
    }
#endif

    uint32_t now = (uint32_t)xTaskGetTickCount();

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
    float q_pol[4];
    float dq_pol[4];
    for (unsigned i = 0; i < 4U; ++i) {
        q_pol[i] = remainderf(g_rl_joint_sign[i] * q_raw[i] + g_rl_joint_offset[i],
                              RL_TWO_PI_RAD);
        dq_pol[i] = g_rl_joint_sign[i] * dq_raw[i];
        if (!isfinite(q_pol[i]) || !isfinite(dq_pol[i])) {
            latch_trip(RL_FAULT_JOINT_OUT_OF_RANGE);
            return;
        }
    }

    chassis_rl_action_t act = {0};
    float support[6] = {0};
    float weight = 0.f;
    if (phase == RL_PHASE_RIGHTING) {
        /* Continue closed-loop leg support and wheel damping throughout
         * the crossfade, including the same timing and sensor checks. */
        const float omega[] = {-imu.wx, -imu.wy, -imu.wz};
        const float wheels[] = {
            g_rl_wheel_sign[0]*move->Wheel_Left.chassis_motor_measure->speed_rads,
            g_rl_wheel_sign[1]*move->Wheel_Right.chassis_motor_measure->speed_rads
        };
        righting_result_t result = chassis_righting_step(&righting, now, gravity, omega,
                                       q_pol, dq_pol, wheels, support);
        if (result >= RIGHTING_TIMEOUT) {
            latch_trip(result == RIGHTING_TIMEOUT ? RL_FAULT_RIGHTING_TIMEOUT :
                       result == RIGHTING_STALLED ? RL_FAULT_RIGHTING_STALLED : RL_FAULT_RIGHTING_INVALID);
            return;
        }
        if (blending && (gravity[2] > -0.90f || fabsf(imu.wx) > 4.0f || fabsf(imu.wy) > 4.0f)) {
            latch_trip(RL_FAULT_RIGHTING_UNSTABLE);
            return;
        }
        if (!blending && result != RIGHTING_READY) {
            handoff_pending = 0U;
        } else if (!handoff_pending) {
            chassis_rl_shadow_reset_history();
            history_tick = now;
            handoff_pending = 1U;
        } else if (chassis_rl_shadow_get_action(&act) && act.init_ok && act.reference_ok &&
                   (uint32_t)(now-act.obs_tick) < (uint32_t)(now-history_tick) &&
                   (uint32_t)(now-act.obs_tick) <= RL_ACTION_MAX_AGE_TICKS &&
                   (uint32_t)(now-act.tick) <= RL_ACTION_MAX_AGE_TICKS) {
            for (unsigned i=0; i<6; ++i) {
                if (!isfinite(act.raw_action[i])) {
                    latch_trip(RL_FAULT_ACTION_NONFINITE);
                    return;
                }
            }
            if (!blending) {
                blending = 1U;
                active_start_tick = now;
            }
            weight = fminf(1.f, (float)(now-active_start_tick)/RIGHTING_BLEND_MS);
            if (weight >= 1.f) {
                phase = RL_PHASE_ACTIVE;
                active_start_tick = now - RL_RAMP_MS;
                blending = handoff_pending = 0U;
            }
        } else if (blending || now-history_tick > RL_ACTION_MAX_AGE_TICKS) {
            latch_trip(RL_FAULT_ACTION_STALE);
            return;
        }
    }
    uint8_t have_fresh_act = (phase == RL_PHASE_RIGHTING || weight >= 1.f);

    if (phase == RL_PHASE_WAIT) {
        int joints_ok = 1;
        for (unsigned i = 0; i < 4U; ++i) {
            if (q_pol[i] < RL_JOINT_MIN_RAD || q_pol[i] > RL_JOINT_MAX_RAD) {
                joints_ok = 0;
                break;
            }
        }
        if (!joints_ok) {
            phase = RL_PHASE_RECOVER;
            recover_start_tick = now;
            recover_ready_ms = 0U;
            handoff_pending = 0U;
            for (unsigned i = 0; i < 4U; ++i) {
                recover_ref[i] = q_pol[i];
            }
        } else {
            if (!chassis_rl_shadow_get_action(&act) || !act.init_ok || !act.reference_ok ||
                (uint32_t)(now - act.tick) > RL_ACTION_MAX_AGE_TICKS) {
                return;
            }
            for (unsigned i = 0; i < 6U; ++i) {
                if (!isfinite(act.raw_action[i])) {
                    latch_trip(RL_FAULT_ACTION_NONFINITE);
                    return;
                }
            }
            have_fresh_act = 1U;
            active_start_tick = now;
            phase = RL_PHASE_ACTIVE;
        }
    }

    if (phase == RL_PHASE_RECOVER) {
        const float max_step = RL_RECOVER_SLEW_RAD_S * 0.001f;
        int settled = 1;
        for (unsigned i = 0; i < 4U; ++i) {
            const float goal = RL_REST_ANGLE_RAD +
                ((i & 1U) ? -RL_RECOVER_EXTENSION_RAD : RL_RECOVER_EXTENSION_RAD);
            float ref_err = remainderf(goal - recover_ref[i], RL_TWO_PI_RAD);
            if (fabsf(ref_err) > max_step) settled = 0;
            if (ref_err > max_step) {
                ref_err = max_step;
            } else if (ref_err < -max_step) {
                ref_err = -max_step;
            }
            recover_ref[i] = remainderf(recover_ref[i] + ref_err, RL_TWO_PI_RAD);

            float pos_err = fabsf(remainderf(goal - q_pol[i], RL_TWO_PI_RAD));
            if (pos_err > RL_RECOVER_DONE_TOL_RAD || fabsf(dq_pol[i]) > RL_RECOVER_DONE_VEL_RADS) {
                settled = 0;
            }
        }

        if (settled) {
            if (recover_ready_ms < RL_RECOVER_HOLD_MS) {
                ++recover_ready_ms;
            }
        } else {
            recover_ready_ms = 0U;
            handoff_pending = 0U;
        }

        if (recover_ready_ms >= RL_RECOVER_HOLD_MS) {
            if (!handoff_pending) {
                chassis_rl_shadow_reset_history();
                handoff_pending = 1U;
            } else if (chassis_rl_shadow_get_action(&act) && act.init_ok && act.reference_ok &&
                       (uint32_t)(now - act.tick) <= RL_ACTION_MAX_AGE_TICKS) {
                for (unsigned i = 0; i < 6U; ++i) {
                    if (!isfinite(act.raw_action[i])) {
                        latch_trip(RL_FAULT_ACTION_NONFINITE);
                        return;
                    }
                }
                have_fresh_act = 1U;
                handoff_pending = 0U;
                active_start_tick = now;
                phase = RL_PHASE_ACTIVE;
            }
        }

        if (phase == RL_PHASE_RECOVER) {
            uint32_t rec_elapsed = (uint32_t)(now - recover_start_tick);
            float rec_ramp = rec_elapsed < RL_RECOVER_RAMP_MS
                ? ((float)rec_elapsed / (float)RL_RECOVER_RAMP_MS) : 1.0f;
            float rec_lim = rec_ramp * RL_RECOVER_MAX_TORQUE_NM;
            float rec_tau[4];
            for (unsigned i = 0; i < 4U; ++i) {
                float err = remainderf(recover_ref[i] - q_pol[i], RL_TWO_PI_RAD);
                float tau_pol = RL_RECOVER_KP * err - RL_RECOVER_KD * dq_pol[i];
                rec_tau[i] = g_rl_joint_torque_sign[i] * clampf(rec_ramp * tau_pol, -rec_lim, rec_lim);
                if (!isfinite(rec_tau[i])) {
                    latch_trip(RL_FAULT_OUTPUT_NONFINITE);
                    return;
                }
            }
            move->Joint_Left_Ahead.set_Tp  = rec_tau[0];
            move->Joint_Left_Back.set_Tp   = rec_tau[1];
            move->Joint_Right_Back.set_Tp  = rec_tau[2];
            move->Joint_Right_Ahead.set_Tp = rec_tau[3];
            move->Wheel_Left.Tp            = 0.0f;
            move->Wheel_Right.Tp           = 0.0f;
            move->Wheel_Left.set_current   = 0;
            move->Wheel_Right.set_current  = 0;
            chassis_control_set_owner(CHASSIS_OWNER_POSITION);

            g_chassis_rl_ctrl.phase = RL_PHASE_RECOVER;
            g_chassis_rl_ctrl.fault_code = RL_FAULT_NONE;
            g_chassis_rl_ctrl.ramp_scale = rec_ramp;
            for (unsigned i = 0; i < 4U; ++i) {
                g_chassis_rl_ctrl.q_target[i] = recover_ref[i];
                g_chassis_rl_ctrl.joint_cmd[i] = rec_tau[i];
            }
            g_chassis_rl_ctrl.v_target[0] = 0.0f;
            g_chassis_rl_ctrl.v_target[1] = 0.0f;
            g_chassis_rl_ctrl.wheel_cmd[0] = 0;
            g_chassis_rl_ctrl.wheel_cmd[1] = 0;
            return;
        }
    }

    if (!have_fresh_act) {
        if (!chassis_rl_shadow_get_action(&act) || !act.init_ok || !act.reference_ok ||
            (uint32_t)(now - act.tick) > RL_ACTION_MAX_AGE_TICKS) {
            latch_trip(RL_FAULT_ACTION_STALE);
            return;
        }
        for (unsigned i = 0; i < 6U; ++i) {
            if (!isfinite(act.raw_action[i])) {
                latch_trip(RL_FAULT_ACTION_NONFINITE);
                return;
            }
        }
    }

    uint32_t elapsed = (uint32_t)(now - active_start_tick);
    float ramp = elapsed < RL_RAMP_MS ? ((float)elapsed / (float)RL_RAMP_MS) : 1.0f;

    if (phase == RL_PHASE_RIGHTING) ramp = weight;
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
        if (phase == RL_PHASE_RIGHTING && !blending) {
            q_target[i] = remainderf(righting.ref[i], RL_TWO_PI_RAD);
        } else if (q_pol[i] < RL_JOINT_SAFE_MIN_RAD || q_pol[i] > RL_JOINT_SAFE_MAX_RAD) {
            latch_trip(RL_FAULT_JOINT_OUT_OF_RANGE);
            return;
        }
        float tau_pol = RL_JOINT_KP * (q_target[i] - q_pol[i]) - RL_JOINT_KD * dq_pol[i];
#if RL_TORQUE_LIMIT_ENABLE
        tau_cmd[i] = g_rl_joint_torque_sign[i] * clampf(ramp * tau_pol, -joint_lim, joint_lim);
#else
        tau_cmd[i] = g_rl_joint_torque_sign[i] * (ramp * tau_pol);
#endif
        if (phase == RL_PHASE_RIGHTING)
            tau_cmd[i] = clampf(tau_cmd[i] + (1.0f-weight)*g_rl_joint_torque_sign[i]*support[i], -22.0f, 22.0f);
        if (!isfinite(tau_cmd[i])) {
            latch_trip(RL_FAULT_OUTPUT_NONFINITE);
            return;
        }
    }

#if RL_TORQUE_LIMIT_ENABLE
    const float wheel_lim = ramp * RL_WHEEL_MAX_TORQUE_NM;
#endif
    float wheel_pd[2];
    for (unsigned j = 0; j < 2U; ++j) {
        float raw = clampf(act.raw_action[4U + j], -100.0f, 100.0f);
        v_target[j] = clampf(RL_WHEEL_ACTION_SCALE * raw,
                             -RL_WHEEL_MAX_VEL_RADS, RL_WHEEL_MAX_VEL_RADS);
        float dq_w = g_rl_wheel_sign[j] * w_raw[j];
        wheel_pd[j] = RL_WHEEL_KV * (v_target[j] - dq_w);
    }
    float assist = breakaway_nm(move, &act, now, w_raw, wheel_pd);
    for (unsigned j = 0; j < 2U; ++j) {
        float tau_w = wheel_pd[j] + wheel_static_friction_ff_nm(v_target[j]) + assist;
#if RL_TORQUE_LIMIT_ENABLE
        tau_w_cmd[j] = g_rl_wheel_sign[j] * clampf(ramp * tau_w, -wheel_lim, wheel_lim);
#else
        tau_w_cmd[j] = g_rl_wheel_sign[j] * (ramp * tau_w);
#endif
        if (phase == RL_PHASE_RIGHTING)
            tau_w_cmd[j] = clampf(tau_w_cmd[j] + (1.0f-weight)*g_rl_wheel_sign[j]*support[4+j], -3.5f, 3.5f);
        float cur = tau_w_cmd[j] * LR_WHEEL_CURRENT_PER_NM;
        if (!isfinite(tau_w_cmd[j]) || !isfinite(cur)) {
            latch_trip(RL_FAULT_OUTPUT_NONFINITE);
            return;
        }
        cur = clampf(cur, -16384.0f, 16384.0f);
        current_cmd[j] = (int16_t)lroundf(cur);
    }

    /* Write back in matching policy-to-actuator order. */
    if (assist != 0.f && ramp > 0.f) {
        ++g_chassis_rl_ctrl.boost_ticks;
        g_chassis_rl_ctrl.last_boost_nm = ramp * assist;
    }
    move->Joint_Left_Ahead.set_Tp  = tau_cmd[0];
    move->Joint_Left_Back.set_Tp   = tau_cmd[1];
    move->Joint_Right_Back.set_Tp  = tau_cmd[2];
    move->Joint_Right_Ahead.set_Tp = tau_cmd[3];
    move->Wheel_Left.Tp            = tau_w_cmd[0];
    move->Wheel_Right.Tp           = tau_w_cmd[1];
    move->Wheel_Left.set_current   = current_cmd[0];
    move->Wheel_Right.set_current  = current_cmd[1];
    chassis_control_set_owner(phase == RL_PHASE_RIGHTING ? CHASSIS_OWNER_POSITION : CHASSIS_OWNER_RL);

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
