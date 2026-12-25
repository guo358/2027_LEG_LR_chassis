#include "chassis_zero_speed.h"
#include <math.h>

#define TRIM_MAX 0.120f        /* m/s */
#define TRIM_RATE 0.25f        /* m/s per second */
#define TRIM_KP 0.30f
#define TRIM_KI 0.85f
#define START_BOOST 0.045f     /* m/s */
#define START_VX_MIN 0.025f    /* m/s */
#define START_VX_MAX 0.350f    /* m/s */
#define START_WHEEL_MAX 0.045f /* m/s */
#define HOLD_WHEEL_MAX 0.350f  /* m/s */
#define HOLD_DIFF_MAX 0.180f   /* m/s */
#define HEIGHT_RESET_M 0.025f  /* m */
#define SETTLE_DELAY_MS 200U
#define CENTER_DELAY_MS 120U

static float limit(float x, float bound)
{
    return fmaxf(-bound, fminf(bound, x));
}

float chassis_zero_speed_step(zero_speed_t *s, uint32_t tick, int enabled,
    float vx, float height, float left, float right)
{
    if (!isfinite(vx) || !isfinite(height) || !isfinite(left) || !isfinite(right)) {
        *s = (zero_speed_t){0};
        return 0.0f;
    }
    if (!s->initialized || fabsf(height - s->height) > HEIGHT_RESET_M) {
        *s = (zero_speed_t){.initialized = 1, .tick = tick, .height = height};
        return 0.0f;
    }
    uint32_t ms = tick - s->tick;
    s->tick = tick;
    if (!ms || ms > 200U) {
        /* Preserve learned integral across brief tick gaps; only re-settle. */
        s->settled_ms = 0U;
        s->centered_ms = 0U;
        s->start_dir = 0;
        s->start_ms = 0U;
        s->armed = 0U;
        s->filtered = 0.0f;
        s->trim = 0.0f;
        return 0.0f;
    }

    /* Pause without wiping learned bias during driving, braking, or brief tilt. */
    if (!enabled ||
        !(fabsf(left) < HOLD_WHEEL_MAX && fabsf(right) < HOLD_WHEEL_MAX) ||
        fabsf(left - right) > HOLD_DIFF_MAX || fabsf(vx) > START_VX_MAX) {
        s->settled_ms = 0U;
        s->centered_ms = 0U;
        s->start_dir = 0;
        s->start_ms = 0U;
        s->armed = 0U;
        s->filtered = 0.0f;
        s->trim = 0.0f;
        return 0.0f;
    }

    float dt = ms * 0.001f;
    float speed = 0.5f * (left + right);
    s->filtered += dt / (0.20f + dt) * (speed - s->filtered);
    if (s->settled_ms < SETTLE_DELAY_MS) {
        s->settled_ms += ms;
        s->trim = 0.0f;
        return 0.0f;
    }

    if (vx != 0.0f) {
        /* One bounded breakaway pulse per deliberate low-speed start.
         * Keep s->integral intact so releasing the stick recovers immediately. */
        s->centered_ms = 0U;
        s->trim = 0.0f;
        int dir = vx > 0.0f ? 1 : -1;
        if (s->armed && fabsf(vx) < START_VX_MIN) return 0.0f;
        if (s->armed) {
            s->armed = 0U;
            s->start_dir = (int8_t)dir;
            s->start_ms = 0U;
        }
        if (dir != s->start_dir || fabsf(vx) < START_VX_MIN ||
            fabsf(speed) >= START_WHEEL_MAX || fabsf(s->filtered) >= START_WHEEL_MAX) {
            s->start_dir = 0;
            return 0.0f;
        }
        s->start_ms += ms;
        if (s->start_ms >= 240U) {
            s->start_dir = 0;
            return 0.0f;
        }
        if (s->start_ms <= 60U) return 0.0f;
        float envelope = 1.0f - fabsf((float)s->start_ms - 150.0f) / 90.0f;
        return dir * START_BOOST * envelope;
    }

    s->start_dir = 0;
    if (s->centered_ms < CENTER_DELAY_MS) {
        s->centered_ms += ms;
        return 0.0f;
    }
    s->armed = 1U;
    /* Keep learned bias at rest. Ignore encoder noise and cap both the
     * integrator and command so the policy remains responsible for balance. */
    float error = -s->filtered;
    if (fabsf(error) < 0.004f) error = 0.0f;
    /* Conditional integration against both the amplitude and slew limits.
     * Use only remaining PI headroom, but always allow bias to unwind. */
    float p = TRIM_KP * error;
    float step = TRIM_RATE * dt;
    float lo = fmaxf(-TRIM_MAX, s->trim - step);
    float hi = fminf( TRIM_MAX, s->trim + step);
    float delta = TRIM_KI * error * dt;
    if (delta > 0.0f)
        delta = fminf(delta, fmaxf(0.0f, hi - p - s->integral));
    else
        delta = fmaxf(delta, fminf(0.0f, lo - p - s->integral));
    s->integral = limit(s->integral + delta, TRIM_MAX);
    s->trim = fmaxf(lo, fminf(hi, p + s->integral));
    return s->trim;
}
