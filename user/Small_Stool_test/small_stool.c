#include "small_stool.h"
#include "LQR_K.h"
#include "wheel_drive.h"
#include "chassis_motor_output.h"
#include "rm26_leg_parameters.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

typedef struct {
    uint32_t feedback_tick;
    float joint[4]; /* CAN order: right back/ahead, left ahead/back */
    uint8_t valid;
    chassis_mode_e mode;
} hold_output_t;
static hold_output_t latest;

/* In model coordinates target (0,-h) on both left and right legs (Y up).
 * Preserve the existing wheel-position test PD gains and 1.2 Nm cap. */
static int leg_hold(const rm26_leg_model_t *model, float height, float theta, const float q[2],
                    const float dq[2], float torque[2])
{
    float target[2];
    if (rm26_leg_inverse(model, height, theta, q[0], q[1], &target[0], &target[1]) != RM26_LEG_OK)
        return 0;
    for (unsigned i = 0; i < 2; ++i) {
        float err = remainderf(target[i] - q[i], 6.283185307f);
        float raw = 3.5f * err - 0.08f * dq[i];
        if (!isfinite(raw)) return 0;
        torque[i] = rm26_leg_torque_command(model, i, fmaxf(-1.2f, fminf(raw, 1.2f)));
    }
    return 1;
}

void small_stool_update(void)
{
    static rm26_leg_model_t left, right;
    static uint8_t initialized;
    if (!initialized) {
        const rm26_leg_side_parameters_t *l = &g_rm26_leg_robot_parameters.left;
        const rm26_leg_side_parameters_t *r = &g_rm26_leg_robot_parameters.right;
        rm26_leg_model_init(&left, &l->linkage, &l->input[0], &l->input[1]);
        rm26_leg_model_init(&right, &r->linkage, &r->input[0], &r->input[1]);
        initialized = 1;
    }
    chassis_state_snapshot_t s;
    hold_output_t out = {0};
    if (chassis_control_get_state(&s) && s.left_model_valid && s.right_model_valid &&
        ((s.mode == CHASSIS_FOOT_HOLD && chassis_input_current() == CHASSIS_INPUT_HOLD) ||
         (s.mode == CHASSIS_HEIGHT_TEST && chassis_input_current() == CHASSIS_INPUT_HEIGHT))) {
        float l[2], r[2];
        /* Snapshot order LF, LB, RF, RB. Model order left LB/LF, right RF/RB. */
        float lq[] = {s.q[1], s.q[0]}, ldq[] = {s.dq[1], s.dq[0]};
        if (leg_hold(&right, s.height_command, -1.570796327f, &s.q[2], &s.dq[2], r) &&
            leg_hold(&left, s.height_command, -1.570796327f, lq, ldq, l)) {
            out = (hold_output_t){s.tick, {r[1], r[0], l[1], l[0]}, 1U, s.mode};
        }
    }
    taskENTER_CRITICAL();
    latest = out;
    taskEXIT_CRITICAL();
}

/* The chassis task cleared all six commands before calling this function. */
uint8_t small_stool_apply(chassis_move_t *move)
{
    taskENTER_CRITICAL();
    hold_output_t out = latest;
    taskEXIT_CRITICAL();
    if (!out.valid || out.mode != move->chassis_mode ||
        (uint32_t)(xTaskGetTickCount() - out.feedback_tick) > CHASSIS_OUTPUT_MAX_AGE_TICKS)
        return 0U;
    move->Joint_Right_Back.set_Tp = out.joint[0];
    move->Joint_Right_Ahead.set_Tp = out.joint[1];
    move->Joint_Left_Ahead.set_Tp = out.joint[2];
    move->Joint_Left_Back.set_Tp = out.joint[3];
    chassis_control_set_owner(CHASSIS_OWNER_POSITION);
    return 1U;
}

/* Fixed-leg LR wheel controller. Only the chassis task changes this state.
 * Require a new switch selection after a fall or runaway wheel. */
static volatile stool_phase_t phase;
static uint32_t load_start, wheel_start, last_step;
static pid_type_def left_pid, right_pid;
#define SUPPORT_RAMP_MS 1000U
#define WHEEL_RAMP_MS 200U
#define HALF_PI_RAD 1.570796327f

stool_phase_t small_stool_phase(void)
{
    return phase;
}

void small_stool_reset(void)
{
    phase = STOOL_WAIT;
    taskENTER_CRITICAL();
    latest.valid = 0U;
    taskEXIT_CRITICAL();
}

static void start_support(pid_type_def *pid, float length)
{
    PID_init(pid, JOINT_CURRENT_KP, JOINT_CURRENT_KI, JOINT_CURRENT_KD,
             JOINT_CURRENT_I_BAND, JOINT_CURRENT_DT, JOINT_CURRENT_MAX_OUT, JOINT_CURRENT_MAX_IOUT);
    pid->pre_fdb = length; /* no derivative kick on entry */
}

static float foot_error(const Leg_state_t *leg, float y)
{
    float dx = leg->model_pose.wheel_x;
    float dy = leg->model_pose.wheel_y - y;
    return dx * dx + dy * dy;
}

/* rm26_leg_vmc uses positive outward radial force (positive work on
 * extension). Legacy chassis_get_F stores the opposite reaction force.
 * Keep the angular spring in each leg's own CAD frame. */
static int support_leg(const Leg_state_t *leg, pid_type_def *pid, float theta_ref,
                       float preload, float scale, float command[2])
{
    float force = preload + PID_calc(pid, leg->leg_L, leg->leg_L_set);
    float angle_err = remainderf(theta_ref - (float)leg->leg_phi0, 6.283185307f);
    float hip = COORDINATE_TP_P * angle_err - COORDINATE_TP_D * leg->leg_d_phi0;
    float tau[2];
    if (rm26_leg_vmc(&leg->model, &leg->model_pose, scale * force, scale * hip, tau)
        != RM26_LEG_OK) return 0;
    for (unsigned i = 0; i < 2; ++i) {
        float torque = rm26_leg_torque_command(&leg->model, i, tau[i]);
        float limit = scale * JOINT_Speed_MAX_OUT;
        command[i] = fmaxf(-limit, fminf(limit, torque));
    }
    return 1;
}

/* The caller clears all six channels. Publish neither side on a failure. */
void small_stool_balance(chassis_move_t *m)
{
    INS_data_t imu;
    if (phase == STOOL_TRIP) return;
    if (!m->Left_Leg.model_valid || !m->Right_Leg.model_valid || !chassis_motors_ready() ||
        !INS_balance_read(&imu) || !isfinite(imu.angle_pitch) || !isfinite(imu.angle_roll) ||
        !isfinite(imu.wx) || !isfinite(imu.wy) ||
        !isfinite(m->Leg_State.kf_x) || !isfinite(m->Leg_State.kf_dx)) {
        if (phase != STOOL_WAIT) phase = STOOL_TRIP;
        return;
    }

    const float vl = -m->Wheel_Left.chassis_motor_measure->speed_rads * WheelRadius;
    const float vr = m->Wheel_Right.chassis_motor_measure->speed_rads * WheelRadius;
    const float left_err = foot_error(&m->Left_Leg, -m->L_set);
    const float right_err = foot_error(&m->Right_Leg, -m->L_set);
    const int near = left_err <= 0.06f*0.06f && right_err <= 0.06f*0.06f;
    const int upright = fabsf(imu.angle_pitch) <= 0.08f && fabsf(imu.angle_roll) <= 0.15f &&
                        fabsf(vl) <= 0.2f && fabsf(vr) <= 0.2f;
    if (!isfinite(vl) || !isfinite(vr) || !isfinite(left_err) || !isfinite(right_err) ||
        fabsf(imu.angle_pitch) > 0.45f || fabsf(imu.angle_roll) > 0.45f ||
        fabsf(vl) > 1.5f || fabsf(vr) > 1.5f || (phase != STOOL_WAIT && !near)) {
        phase = STOOL_TRIP;
        return;
    }

    uint32_t now = xTaskGetTickCount();
    if (phase != STOOL_WAIT && now - last_step > CHASSIS_OUTPUT_MAX_AGE_TICKS) {
        phase = STOOL_TRIP;
        return;
    }
    last_step = now;
    if (phase == STOOL_WAIT) {
        if (!upright || !near) {
            small_stool_apply(m); /* low-torque positioning only */
            return;
        }
        load_start = now;
        start_support(&left_pid, m->Left_Leg.leg_L);
        start_support(&right_pid, m->Right_Leg.leg_L);
        phase = STOOL_LOADING;
    }
    if (phase == STOOL_LOADING) {
        m->Leg_State.kf_x = 0.0;
        if (now - load_start >= SUPPORT_RAMP_MS && upright &&
            left_err <= 0.03f*0.03f && right_err <= 0.03f*0.03f) {
            wheel_start = now;
            phase = STOOL_BALANCE;
        }
    }
    uint32_t elapsed = now - load_start;
    float scale = elapsed < SUPPORT_RAMP_MS ? (float)elapsed / SUPPORT_RAMP_MS : 1.0f;
    float roll = -imu.angle_roll * StabRollForceKP - imu.wx * StabRollForceKD;
    roll = fmaxf(-StabRollForceMAX, fminf(roll, StabRollForceMAX));
    float l[2], r[2];
    if (!support_leg(&m->Left_Leg, &left_pid, -HALF_PI_RAD, STOOL_SUPPORT_N - roll, scale, l) ||
        !support_leg(&m->Right_Leg, &right_pid, -HALF_PI_RAD, STOOL_SUPPORT_N + roll, scale, r)) {
        phase = STOOL_TRIP;
        return;
    }

    if (phase == STOOL_BALANCE) {
        /* Fixed-leg LR wheel law. x_ref, v_ref and steering torque are zero. */
        double *k = m->Left_Leg.K;
        LQR_K(m->L_set, k);
        double torque = k[4] * m->Leg_State.kf_x + k[6] * m->Leg_State.kf_dx
                      + k[8] * imu.angle_pitch + k[10] * imu.wy;
        if (!isfinite(torque)) {
            phase = STOOL_TRIP;
            return;
        }
        float cap = Maxout_3508 * fminf(1.0f, (float)(now - wheel_start) / WHEEL_RAMP_MS);
        float limited = fmaxf(-cap, fminf(cap, (float)torque));
        m->Wheel_Left.Tp = limited;
        m->Wheel_Right.Tp = -limited;
        m->Wheel_Left.set_current = (int16_t)(limited * LR_WHEEL_CURRENT_PER_NM);
        m->Wheel_Right.set_current = -m->Wheel_Left.set_current;
        chassis_control_set_owner(CHASSIS_OWNER_BALANCE);
    } else {
        chassis_control_set_owner(CHASSIS_OWNER_POSITION);
    }
    m->Joint_Right_Back.set_Tp = r[1];
    m->Joint_Right_Ahead.set_Tp = r[0];
    m->Joint_Left_Ahead.set_Tp = l[1];
    m->Joint_Left_Back.set_Tp = l[0];
}
