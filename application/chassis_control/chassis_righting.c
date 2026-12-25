#include "chassis_righting.h"
#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f
#define REST_Q (-0.32033f)
#define RIGHTING_TIMEOUT_MS 8000U
#define SETTLE_MS 80U
#define FAST_SETTLE_MS 50U
#define SUPPORT_MS 250U
#define ASSIST_ENTRY_COS 0.90630779f  /* cos(25 deg), total body tilt */
#define ASSIST_ENTRY_RAD 0.43633231f  /* 25 deg, predicted pitch */
#define WHEEL_ENTER_COS 0.65f
#define WHEEL_EXIT_COS  0.60f
#define ASSIST_CAUGHT_COS 0.8660254f
#define WHEEL_FADE_MS 25.f
#define ROLLBACK_KD 0.55f
#define ROLLBACK_MAX_NM 0.75f
#define PITCH_LOOKAHEAD_S 0.060f
#define STALLED_TIMEOUT_MS 500U
#define MAX_TRAVEL_RAD 18.85f
#define SYNC_TOLERANCE_RAD 0.40f
#define STANCE_EXTENSION_RAD (-0.08f)

/* g[2] approaches -1 as the chassis comes upright. Require a sustained
 * fall before reversing a tuck, but react immediately to inversion. */
#define FLIP_ENTER_Z       (-0.60f)
#define FLIP_EXIT_Z        (-0.69f)
#define FLIP_RETRY_Z       (-0.50f)
#define FLIP_EXIT_MS       35U
#define FLIP_RETRY_MS      120U
#define TUCK_LOCK_MS       300U

/* A leg can track its reference while the body is still lying on the ground.
 * Detect this separately from a stalled actuator. Angles are in radians. */
#define TUCK_QUIET_MS       450U
#define TUCK_MIN_PITCH      0.78f
#define TUCK_MAX_PITCH      1.18f
#define TUCK_PITCH_DRIFT    0.05f
#define TUCK_QUIET_RATE     0.25f
#define ASSIST_DURATION_MS  450U
#define ASSIST_MAX_ATTEMPTS 2U
#define ASSIST_FIRST_SWING  0.70f
#define ASSIST_EXTRA_SWING  0.25f

/* Joint PD gains, torque ceiling (Nm) and reference rate (rad/s). */
typedef struct {
    float kp, kd, torque_cap, rate;
} righting_pd_t;

static const righting_pd_t gains[] = {
    [RIGHTING_STAGE_SIDE]      = {65.f, 2.5f, 20.f, 3.5f},
    [RIGHTING_STAGE_FLIP]      = {58.f, 2.8f, 18.f, 3.2f},
    [RIGHTING_STAGE_TUCK]      = {52.f, 2.8f, 18.f, 3.2f},
    [RIGHTING_STAGE_STABILIZE] = {50.f, 3.0f, 18.f, 3.0f},
    [RIGHTING_STAGE_SUPPORT]   = {52.f, 2.8f, 18.f, 0.0f},
};

/* Count only consecutive quiet samples. Reset the anchor on actual progress,
 * including slow movement whose instantaneous speed stays below the gate. */
static void update_tuck_progress(righting_state_t *s, uint32_t dt, float rate2,
                                 const float g[3])
{
    float angle = fabsf(s->pitch_filt);
    if (s->stage != RIGHTING_STAGE_TUCK || g[2] >= 0.f ||
        fabsf(g[1]) > 0.40f || angle < TUCK_MIN_PITCH || angle > TUCK_MAX_PITCH ||
        rate2 > TUCK_QUIET_RATE * TUCK_QUIET_RATE || s->stalled_ms ||
        fabsf(s->pitch_filt - s->tuck_pitch_anchor) > TUCK_PITCH_DRIFT) {
        s->tuck_pitch_anchor = s->pitch_filt;
        s->tuck_quiet_ms = 0U;
        return;
    }
    s->tuck_quiet_ms += dt;
}

static void start_assist(righting_state_t *s, uint32_t now)
{
    /* The normal rear flip sweeps negative. For a forward fall the normal
     * pitch compensation also drives the common leg angle negative. Fix each
     * endpoint once so that a stationary body cannot command endless rotation. */
    float swing = ASSIST_FIRST_SWING + ASSIST_EXTRA_SWING * s->assist_count;
    for (unsigned i = 0; i < 4; i += 2) {
        s->assist_center[i/2] = 0.5f * (s->ref[i] + s->ref[i+1]) - swing;
    }
    ++s->assist_count;
    s->assist_active = 1U;
    s->assist_start = now;
    s->tuck_quiet_ms = s->flip_retry_ms = s->flip_exit_ms = 0U;
}

static uint8_t select_stage(righting_state_t *s, uint32_t now, uint32_t dt,
                            const float g[3], float leg_error)
{
    uint8_t previous = s->stage;
    if (fabsf(g[1]) > 0.65f ||
        (previous == RIGHTING_STAGE_SIDE && fabsf(g[1]) > 0.52f)) {
        s->flip_exit_ms = s->flip_retry_ms = 0U;
        s->assist_active = 0U;
        return RIGHTING_STAGE_SIDE;
    }

    if (previous == RIGHTING_STAGE_SUPPORT) {
        /* Keep the leg references reached during the stroke. Do not push
         * towards the remaining swing endpoint while wheels catch the body. */
        if (g[2] >= 0.f) return RIGHTING_STAGE_FLIP;
        if (now - s->tuck_start < SUPPORT_MS && g[2] <= FLIP_ENTER_Z)
            return RIGHTING_STAGE_SUPPORT;
    }

    if (previous == RIGHTING_STAGE_FLIP) {
        s->flip_exit_ms = g[2] <= FLIP_EXIT_Z ? s->flip_exit_ms + dt : 0U;
        /* A new severe fall takes priority over the short recovery stroke. */
        if (g[2] >= 0.f) s->assist_active = 0U;
        int stroke_done = s->assist_active && now - s->assist_start >= ASSIST_DURATION_MS;
        int caught = s->assist_active && g[2] <= -ASSIST_CAUGHT_COS;
        if (!caught && !stroke_done && s->flip_exit_ms < FLIP_EXIT_MS)
            return RIGHTING_STAGE_FLIP;
        int support = s->assist_active && g[2] <= FLIP_EXIT_Z;
        s->assist_active = 0U;
        s->flip_exit_ms = s->flip_retry_ms = 0U;
        s->tuck_start = now;
        return support ? RIGHTING_STAGE_SUPPORT : RIGHTING_STAGE_TUCK;
    }

    if (previous == RIGHTING_STAGE_IDLE || previous == RIGHTING_STAGE_SIDE) {
        s->tuck_start = now;
        s->flip_retry_ms = 0U;
        if (g[2] > FLIP_ENTER_Z) return RIGHTING_STAGE_FLIP;
    } else {
        /* Lock only the return to FLIP. STABILIZE and RL remain available. */
        int unlocked = now - s->tuck_start >= TUCK_LOCK_MS;
        if (unlocked && s->tuck_quiet_ms >= TUCK_QUIET_MS &&
            s->assist_count < ASSIST_MAX_ATTEMPTS) {
            start_assist(s, now);
            return RIGHTING_STAGE_FLIP;
        }
        /* Near the -0.50 boundary, let the quiet detector finish instead of
         * retriggering a full sweep on small changes of the gravity estimate. */
        int retry = unlocked && g[2] > FLIP_RETRY_Z && !s->tuck_quiet_ms;
        s->flip_retry_ms = retry ? s->flip_retry_ms + dt : 0U;
        if (g[2] >= 0.f || s->flip_retry_ms >= FLIP_RETRY_MS) {
            s->flip_retry_ms = 0U;
            return RIGHTING_STAGE_FLIP;
        }
    }
    return (leg_error > 0.35f || g[2] > -0.85f)
        ? RIGHTING_STAGE_TUCK : RIGHTING_STAGE_STABILIZE;
}

static float limit(float x, float cap)
{
    return fmaxf(-cap, fminf(x, cap));
}

/* Policy axes already account for mirrored motors. Unwrap the second
 * sprocket relative to the first before computing a leg's common angle. */
static float leg_center(const float *q)
{
    return q[0] + 0.5f * remainderf(q[1] - q[0], TWO_PI);
}

/* Horizon-style swing. Keep the two sprockets' differential angle for
 * extension and shift their common angle for body support. */
static void plan_swing(const righting_state_t *s, const float down[3],
                       float pitch, uint32_t elapsed,
                       unsigned side, float *center, float *extension)
{
    *center = REST_Q;
    *extension = STANCE_EXTENSION_RAD;
    switch (s->stage) {
    case RIGHTING_STAGE_SIDE: {
        int grounded = (side == 0U) == (down[1] >= 0.f);
        float stroke = sinf(0.004f * (float)elapsed);
        *center += (grounded ? 1.10f : -0.50f) * stroke;
        *extension = grounded ? 0.26f : -0.10f;
        break;
    }
    case RIGHTING_STAGE_FLIP:
        if (s->assist_active) {
            *center = s->assist_center[side];
            *extension = -0.15f;
        } else if (s->sweeping) {
            *center = leg_center(s->ref + 2U * side) - 0.45f;
            *extension = 0.32f;
        } else {
            *center -= 1.18f * limit(pitch, 1.20f);
            *extension = -0.15f;
        }
        break;
    case RIGHTING_STAGE_TUCK:
        *center -= 1.18f * limit(pitch, 1.30f);
        break;
    case RIGHTING_STAGE_STABILIZE:
        *center -= 1.18f * limit(pitch, 0.45f);
        break;
    default:
        break; /* SUPPORT freezes the references via its zero slew rate. */
    }
}

righting_result_t chassis_righting_step(righting_state_t *s, uint32_t now,
    const float g[3], const float omega[3], const float q[4], const float dq[4],
    const float wheel[2], float torque[6])
{
    memset(torque, 0, 6 * sizeof(float));
    float norm2 = 0.0f, rate2 = 0.0f;
    for (unsigned i = 0; i < 3; ++i) {
        norm2 += g[i] * g[i];
        rate2 += omega[i] * omega[i];
    }
    if (!(norm2 > 0.96f && norm2 < 1.04f && rate2 < 400.0f))
        return RIGHTING_INVALID;
    for (unsigned i = 0; i < 4; ++i)
        if (!isfinite(q[i]) || !(fabsf(dq[i]) < 50.0f)) return RIGHTING_INVALID;
    for (unsigned i = 0; i < 2; ++i)
        if (!(fabsf(wheel[i]) < 160.0f)) return RIGHTING_INVALID;

    float pitch = atan2f(g[0], -g[2]);
    if (!s->initialized) {
        s->start = s->last = now;
        s->stable_ms = 0U;
        s->stalled_ms = 0U;
        s->pitch_filt = s->tuck_pitch_anchor = pitch;
        s->tuck_quiet_ms = 0U;
        s->assist_count = s->assist_active = 0U;
        s->wheel_engaged = 0U;
        s->wheel_mix = s->rollback_nm = 0.f;
        s->stage = RIGHTING_STAGE_IDLE;
        s->flip_exit_ms = s->flip_retry_ms = 0U;
        s->initialized = 1U;
        memcpy(s->ref, q, sizeof(s->ref));
        for (unsigned i = 0; i < 4; i += 2)
            s->ref[i + 1] = q[i] + remainderf(q[i + 1] - q[i], TWO_PI);
    }
    uint32_t dt = now - s->last, elapsed = now - s->start;
    s->last = now;
    if (dt > 10U || elapsed >= RIGHTING_TIMEOUT_MS) return RIGHTING_TIMEOUT;

    /* First-order LPF on sagittal pitch (tau = 30 ms) to reject impact spikes and delay jitter. */
    float alpha = (float)dt / (30.0f + (float)dt);
    s->pitch_filt = remainderf(s->pitch_filt + alpha * remainderf(pitch - s->pitch_filt, TWO_PI), TWO_PI);

    float max_leg_err = 0.0f;
    for (unsigned i = 0; i < 4; ++i) {
        float nom = REST_Q + ((i & 1U) ? -STANCE_EXTENSION_RAD : STANCE_EXTENSION_RAD);
        float e = fabsf(remainderf(q[i] - nom, TWO_PI));
        if (e > max_leg_err) max_leg_err = e;
    }

    update_tuck_progress(s, dt, rate2, g);
    if (s->assist_count >= ASSIST_MAX_ATTEMPTS && s->tuck_quiet_ms >= TUCK_QUIET_MS)
        return RIGHTING_STALLED;

    /* Normalized down vector keeps the angular thresholds independent of
     * small gravity norm errors. Body +Y is the physical pitch rate. */
    float inv_norm = 1.f / sqrtf(norm2);
    const float down[3] = {g[0]*inv_norm, g[1]*inv_norm, g[2]*inv_norm};
    uint8_t stage = select_stage(s, now, dt, down, max_leg_err);
    s->stage = stage;
    /* Don't command a reverse stroke when rocking across the entry angle. */
    s->sweeping = stage == RIGHTING_STAGE_FLIP && !s->assist_active &&
                  (down[2] > 0.05f || down[0] < (s->sweeping ? -0.45f : -0.85f));
    const righting_pd_t *pd = &gains[stage];
    float ramp = fminf(1.0f, (float)elapsed / 150.0f);
    float slew = pd->rate * (0.001f * (float)dt);
    float phase_error = remainderf(leg_center(q) - leg_center(q + 2), TWO_PI);

    /* A short low-rate upright window can start handoff during support.
     * An outward trajectory must remain inside the pitch gate as well. */
    float predicted = pitch + PITCH_LOOKAHEAD_S * omega[1];
    const float entry_cos = s->assist_count ? ASSIST_ENTRY_COS : 0.965f;
    const float predicted_limit = s->assist_count ? ASSIST_ENTRY_RAD : 0.26f;
    int returning = pitch * omega[1] > 0.f && fabsf(pitch) > 0.035f;
    int stable = (stage == RIGHTING_STAGE_STABILIZE ||
                  (stage == RIGHTING_STAGE_SUPPORT && max_leg_err <= 0.35f)) &&
                 -down[2] >= entry_cos && rate2 < 0.81f &&
                 fabsf(predicted) <= predicted_limit &&
                 !(returning && fabsf(omega[1]) > 0.45f) &&
                 fabsf(wheel[0]) < 16.0f && fabsf(wheel[1]) < 16.0f;
    int stalled = 0;
    stable &= fabsf(phase_error) < SYNC_TOLERANCE_RAD;
    float cmd[6] = {0.0f};

    /* LR has joint position/rate feedback here, not Horizon's IQ loop.
     * Add common torque only after reaching the support pose. The final
     * PD clamp also bounds this term. Never push through a stalled joint. */
    float push[2] = {0.f, 0.f};
    if (rate2 < 0.25f && !s->stalled_ms) {
        if (stage == RIGHTING_STAGE_SIDE) {
            unsigned side = down[1] >= 0.f ? 0U : 1U;
            float angle, ext;
            plan_swing(s, down, pitch, elapsed, side, &angle, &ext);
            float err = remainderf(angle - leg_center(q + 2U * side), TWO_PI);
            if (fabsf(err) < 0.2f)
                push[side] = limit(4.f * err, 0.75f);
        } else if (stage == RIGHTING_STAGE_FLIP && s->assist_active &&
                   fabsf(phase_error) < SYNC_TOLERANCE_RAD &&
                   fabsf(remainderf(s->assist_center[0] - leg_center(q), TWO_PI)) < 0.2f &&
                   fabsf(remainderf(s->assist_center[1] - leg_center(q+2), TWO_PI)) < 0.2f) {
            push[0] = push[1] = -limit(fabsf(pitch), 0.75f);
        }
    }
    for (unsigned i = 0; i < 4; i += 2) {
        float center_leg, ext_leg;
        plan_swing(s, down, pitch, elapsed, i/2, &center_leg, &ext_leg);
        /* Negative sweep. Rate-limit the leader rather than increasing the
         * lagging leg's torque. Never synchronize asymmetric side strokes. */
        float lead = i == 0U ? -phase_error : phase_error;
        float leg_slew = slew;
        if (s->sweeping && lead > SYNC_TOLERANCE_RAD)
            leg_slew *= 1.f - limit(lead - SYNC_TOLERANCE_RAD, 0.6f);
        float mid = leg_center(s->ref + i);
        float half_diff = 0.5f * remainderf(s->ref[i] - s->ref[i + 1U], TWO_PI);
        float ext_err = ext_leg - half_diff;
        /* Decouple extension slew from common swing so large swings cannot
         * starve leg retraction (avoiding full-extension pole-vaulting). */
        float ext_budget = (stage == RIGHTING_STAGE_TUCK && fabsf(ext_err) > 0.25f)
            ? (0.65f * leg_slew) : (0.40f * leg_slew);
        float ext_step = limit(ext_err, ext_budget);
        float mid_budget = fmaxf(0.f, leg_slew - fabsf(ext_step));
        float mid_step = limit(remainderf(center_leg - mid, TWO_PI), mid_budget);
        float new_mid = mid + mid_step;
        float new_ext = half_diff + ext_step;
        for (unsigned k = i; k <= i + 1; ++k) {
            float target_k = new_mid + (k == i ? new_ext : -new_ext);
            float step = limit(remainderf(target_k - s->ref[k], TWO_PI), leg_slew);
            s->travel[k] += fabsf(step);
            if (s->travel[k] > MAX_TRAVEL_RAD) return RIGHTING_TIMEOUT;
            s->ref[k] += step;
            float err = remainderf(s->ref[k] - q[k], TWO_PI);
            if (fabsf(err) > 1.6f) return RIGHTING_STALLED;
            if (err > 0.85f) {
                s->ref[k] = q[k] + 0.85f;
                err = 0.85f;
            } else if (err < -0.85f) {
                s->ref[k] = q[k] - 0.85f;
                err = -0.85f;
            }
            if (fabsf(err) > 0.26f && fabsf(dq[k]) < 0.1f) stalled = 1;
            cmd[k] = ramp * limit(pd->kp * err - pd->kd * dq[k] + push[i/2], pd->torque_cap);
            stable &= fabsf(q[k] - REST_Q) < 0.40f && fabsf(dq[k]) < 1.5f &&
                      fabsf(err) < 0.22f;
        }
    }
    s->stalled_ms = stalled ? s->stalled_ms + dt : 0U;
    if (s->stalled_ms >= STALLED_TIMEOUT_MS) return RIGHTING_STALLED;

    /* Enter even if the leg references have not yet reached the nominal
     * standing pose. Fade between braking and balance, with speed limits
     * applied to the combined wheel command. */
    if (stage == RIGHTING_STAGE_SIDE || -down[2] < WHEEL_EXIT_COS) {
        s->wheel_engaged = 0U;
        s->wheel_mix = 0.f;
    } else if (-down[2] >= WHEEL_ENTER_COS) {
        s->wheel_engaged = 1U;
    }
    s->rollback_nm = 0.f;
    if (s->wheel_engaged || stage == RIGHTING_STAGE_TUCK ||
        stage == RIGHTING_STAGE_STABILIZE || stage == RIGHTING_STAGE_SUPPORT) {
        float target_mix = 0.f;
        if (s->wheel_engaged) {
            if (stage == RIGHTING_STAGE_SUPPORT) {
                target_mix = 1.f;
            } else if (stage == RIGHTING_STAGE_TUCK && max_leg_err > 0.85f) {
                target_mix = 0.f;
            } else {
                target_mix = (elapsed >= 25U || max_leg_err <= 0.35f) ? 1.f : 0.f;
            }
            /* Wheel acceleration produces the opposite reaction on the body.
             * Add damping only while pitch magnitude is increasing. */
            if (target_mix > 0.f && returning)
                s->rollback_nm = limit(ROLLBACK_KD * omega[1], ROLLBACK_MAX_NM);
        }
        s->wheel_mix += limit(target_mix - s->wheel_mix, (float)dt / WHEEL_FADE_MS);
        for (unsigned j = 0; j < 2; ++j) {
            float brake = limit(-0.22f * wheel[j], 1.5f);
            float bal = 10.f * pitch + 1.4f * omega[1] + s->rollback_nm - 0.035f * wheel[j];
            float lo = limit(0.60f * (-24.0f - wheel[j]), 3.0f);
            float hi = limit(0.60f * (24.0f - wheel[j]), 3.0f);
            float demand = brake + s->wheel_mix * (bal - brake);
            cmd[4+j] = ramp * fmaxf(lo, fminf(hi, demand));
        }
    }

    memcpy(torque, cmd, sizeof(cmd));
    s->stable_ms = stable ? s->stable_ms + dt : 0U;
    uint32_t required = s->assist_count ? FAST_SETTLE_MS : SETTLE_MS;
    return s->stable_ms >= required ? RIGHTING_READY : RIGHTING_WORKING;
}
