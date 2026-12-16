#include "rm26_leg_model.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define RM26_LEG_PI 3.14159265358979323846f
#define RM26_LEG_TWO_PI (2.0f * RM26_LEG_PI)
#define RM26_LEG_LENGTH_EPS_M 1.0e-6f
#define RM26_LEG_CLOSURE_TOL_M 1.0e-5f
#define RM26_LEG_SINGULAR_REL 1.0e-5f

typedef struct { float x; float y; } rm26_vec2_t;

static uint8_t rm26_finite(float v)
{
    return (uint8_t)((v == v) && (v <= FLT_MAX) && (v >= -FLT_MAX));
}

static float rm26_wrap(float angle)
{
    return remainderf(angle, RM26_LEG_TWO_PI);
}

static rm26_vec2_t rm26_add(rm26_vec2_t a, rm26_vec2_t b)
{
    rm26_vec2_t r = {a.x + b.x, a.y + b.y};
    return r;
}

static rm26_vec2_t rm26_sub(rm26_vec2_t a, rm26_vec2_t b)
{
    rm26_vec2_t r = {a.x - b.x, a.y - b.y};
    return r;
}

static rm26_vec2_t rm26_scale(rm26_vec2_t a, float s)
{
    rm26_vec2_t r = {a.x * s, a.y * s};
    return r;
}

static rm26_vec2_t rm26_perp(rm26_vec2_t a)
{
    rm26_vec2_t r = {-a.y, a.x};
    return r;
}

static float rm26_dot(rm26_vec2_t a, rm26_vec2_t b)
{
    return a.x * b.x + a.y * b.y;
}

static float rm26_cross(rm26_vec2_t a, rm26_vec2_t b)
{
    return a.x * b.y - a.y * b.x;
}

static float rm26_norm(rm26_vec2_t a)
{
    return sqrtf(rm26_dot(a, a));
}

static rm26_vec2_t rm26_polar(float length, float angle)
{
    rm26_vec2_t r = {length * cosf(angle), length * sinf(angle)};
    return r;
}

static rm26_vec2_t rm26_rotate(rm26_vec2_t a, float angle)
{
    const float c = cosf(angle);
    const float s = sinf(angle);
    rm26_vec2_t r = {c * a.x - s * a.y, s * a.x + c * a.y};
    return r;
}

static uint8_t rm26_sign_valid(float s)
{
    return (uint8_t)(rm26_finite(s) && fabsf(fabsf(s) - 1.0f) < 1.0e-6f);
}

static uint8_t rm26_input_valid(const rm26_leg_input_mapping_t *p)
{
    if (!p->configured || !rm26_finite(p->offset_rad)
        || !rm26_sign_valid(p->direction)
        || !rm26_sign_valid(p->torque_command_sign)
        || !rm26_finite(p->transmission_ratio)
        || p->transmission_ratio < 1.0e-6f) {
        return 0U;
    }
    return (uint8_t)(!p->limits_enabled
        || (rm26_finite(p->motor_min_rad) && rm26_finite(p->motor_max_rad)
            && p->motor_min_rad < p->motor_max_rad));
}

static uint8_t rm26_geometry_valid(const rm26_leg_geometry_t *g)
{
    const float lengths[] = {
        g->hip_to_thigh_pivot_m, g->hip_to_knee_m,
        g->hip_to_small_end_m, g->long_link_to_coupler_m,
        g->coupler_length_m, g->long_link_to_upper_m,
        g->thigh_pivot_to_knee_m, g->upper_link_length_m,
        g->knee_to_upper_m, g->knee_to_wheel_m
    };
    uint8_t i;
    for (i = 0U; i < sizeof(lengths) / sizeof(lengths[0]); ++i) {
        if (!rm26_finite(lengths[i]) || lengths[i] <= RM26_LEG_LENGTH_EPS_M) {
            return 0U;
        }
    }
    /* The analytic reduction is valid only for the verified parallelogram.
     * Never silently apply it to a different set of CAD dimensions. */
    return (uint8_t)(
        fabsf(g->hip_to_knee_m - g->hip_to_thigh_pivot_m
              - g->thigh_pivot_to_knee_m) <= RM26_LEG_LENGTH_EPS_M
        && fabsf(g->upper_link_length_m - g->thigh_pivot_to_knee_m)
              <= RM26_LEG_LENGTH_EPS_M
        && fabsf(g->long_link_to_upper_m - g->knee_to_upper_m)
              <= RM26_LEG_LENGTH_EPS_M
        && rm26_finite(g->long_link_upper_offset_rad)
        && rm26_finite(g->shank_wheel_offset_rad)
        && rm26_sign_valid(g->cad_to_control_x_sign)
        && rm26_sign_valid(g->cad_to_control_y_sign)
        && (g->closure_branch == -1 || g->closure_branch == 1)
        && (g->upper_branch == -1 || g->upper_branch == 1));
}

/* Circle intersection; branch is sign(cross(c2-c1, result-c1)).
 * Coincident centres and tangent circles have no regular inverse/Jacobian. */
static rm26_leg_status_e rm26_circle(
    rm26_vec2_t c1, float r1, rm26_vec2_t c2, float r2,
    int8_t branch, rm26_vec2_t *result)
{
    const rm26_vec2_t delta = rm26_sub(c2, c1);
    const float distance = rm26_norm(delta);
    float along;
    float height_sq;
    rm26_vec2_t unit;
    if (!rm26_finite(distance)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    if (distance < RM26_LEG_LENGTH_EPS_M) {
        return RM26_LEG_ERR_SINGULAR;
    }
    if (distance > r1 + r2 + RM26_LEG_LENGTH_EPS_M
        || distance < fabsf(r1 - r2) - RM26_LEG_LENGTH_EPS_M) {
        return RM26_LEG_ERR_OUT_OF_RANGE;
    }
    along = (r1 * r1 - r2 * r2 + distance * distance) / (2.0f * distance);
    height_sq = r1 * r1 - along * along;
    if (height_sq <= RM26_LEG_SINGULAR_REL * RM26_LEG_SINGULAR_REL * r1 * r1) {
        return RM26_LEG_ERR_SINGULAR;
    }
    unit = rm26_scale(delta, 1.0f / distance);
    *result = rm26_add(c1, rm26_add(
        rm26_scale(unit, along),
        rm26_scale(rm26_perp(unit), (float)branch * sqrtf(height_sq))));
    return RM26_LEG_OK;
}

static uint8_t rm26_in_limits(const rm26_leg_input_mapping_t *p, float q)
{
    return (uint8_t)(rm26_finite(q) && (!p->limits_enabled
        || (q >= p->motor_min_rad && q <= p->motor_max_rad)));
}

/* Select the equivalent raw encoder turn nearest the seed. */
static uint8_t rm26_to_motor(
    const rm26_leg_input_mapping_t *p, float angle, float seed, float *q)
{
    const float scale = p->direction * p->transmission_ratio;
    const float period = RM26_LEG_TWO_PI / fabsf(scale);
    float base = (angle - p->offset_rad) / scale;
    float turns = roundf((seed - base) / period);
    if (p->limits_enabled) {
        const float lower = ceilf((p->motor_min_rad - base) / period);
        const float upper = floorf((p->motor_max_rad - base) / period);
        if (lower > upper) {
            return 0U;
        }
        if (turns < lower) turns = lower;
        if (turns > upper) turns = upper;
    }
    *q = base + turns * period;
    return rm26_in_limits(p, *q);
}

rm26_leg_status_e rm26_leg_model_init(
    rm26_leg_model_t *model, const rm26_leg_geometry_t *geometry,
    const rm26_leg_input_mapping_t *input_q1,
    const rm26_leg_input_mapping_t *input_q2)
{
    if (model == NULL) return RM26_LEG_ERR_INVALID_CONFIG;
    model->valid = 0U;
    if (geometry == NULL || input_q1 == NULL || input_q2 == NULL) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    model->geometry = *geometry;
    model->input[0] = *input_q1;
    model->input[1] = *input_q2;
    if (!geometry->configured || !input_q1->configured || !input_q2->configured) {
        return RM26_LEG_ERR_UNCONFIGURED;
    }
    if (!rm26_geometry_valid(geometry)
        || !rm26_input_valid(input_q1) || !rm26_input_valid(input_q2)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    model->valid = 1U;
    return RM26_LEG_OK;
}

uint8_t rm26_leg_model_is_configured(const rm26_leg_model_t *model)
{
    return (uint8_t)(model != NULL && model->valid);
}

rm26_leg_status_e rm26_leg_solve(
    const rm26_leg_model_t *model, float motor_q1, float motor_q2,
    float motor_dq1, float motor_dq2, rm26_leg_pose_t *pose,
    float *d_length, float *d_theta)
{
    const rm26_leg_geometry_t *g;
    rm26_vec2_t e, b, a, k, c, d, ea, ba, ec, kw, w;
    rm26_vec2_t j1, j2, velocity;
    float alpha, beta, denominator, phi1, phi2, upper_cross;
    float scale1, scale2, determinant, column_product;
    rm26_leg_status_e status;
    uint8_t i;

    if (pose == NULL || d_length == NULL || d_theta == NULL) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    memset(pose, 0, sizeof(*pose));
    *d_length = 0.0f;
    *d_theta = 0.0f;
    if (!rm26_leg_model_is_configured(model)) return RM26_LEG_ERR_UNCONFIGURED;
    if (!rm26_finite(motor_q1) || !rm26_finite(motor_q2)
        || !rm26_finite(motor_dq1) || !rm26_finite(motor_dq2)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    if (!rm26_in_limits(&model->input[0], motor_q1)
        || !rm26_in_limits(&model->input[1], motor_q2)) {
        return RM26_LEG_ERR_OUT_OF_RANGE;
    }
    g = &model->geometry;
    scale1 = model->input[0].direction * model->input[0].transmission_ratio;
    scale2 = model->input[1].direction * model->input[1].transmission_ratio;
    alpha = rm26_wrap(model->input[0].offset_rad + scale1 * motor_q1);
    beta = rm26_wrap(model->input[1].offset_rad + scale2 * motor_q2);
    if (!rm26_finite(alpha) || !rm26_finite(beta)) return RM26_LEG_ERR_INVALID_CONFIG;
    e = rm26_polar(g->hip_to_thigh_pivot_m, alpha);
    b = rm26_polar(g->hip_to_small_end_m, beta);
    status = rm26_circle(e, g->long_link_to_coupler_m, b,
                        g->coupler_length_m, g->closure_branch, &a);
    if (status != RM26_LEG_OK) return status;

    ea = rm26_sub(a, e);
    ba = rm26_sub(a, b);
    ec = rm26_scale(rm26_rotate(ea, g->long_link_upper_offset_rad),
                    g->long_link_to_upper_m / g->long_link_to_coupler_m);
    k = rm26_polar(g->hip_to_knee_m, alpha);
    c = rm26_add(e, ec);
    /* Exact non-crossed E-C-D-K parallelogram, not a fitted surrogate. */
    d = rm26_add(k, ec);
    upper_cross = rm26_cross(rm26_sub(k, c), rm26_sub(d, c));
    if (fabsf(upper_cross) <= RM26_LEG_SINGULAR_REL
        * g->upper_link_length_m * g->knee_to_upper_m) {
        return RM26_LEG_ERR_SINGULAR;
    }
    if ((float)g->upper_branch * upper_cross < 0.0f) return RM26_LEG_ERR_BRANCH;
    kw = rm26_scale(rm26_rotate(ec, g->shank_wheel_offset_rad),
                    g->knee_to_wheel_m / g->long_link_to_upper_m);
    w = rm26_add(k, kw);
    pose->closure_error_m = fmaxf(
        fabsf(rm26_norm(ba) - g->coupler_length_m),
        fmaxf(fabsf(rm26_norm(rm26_sub(d, c)) - g->upper_link_length_m),
              fabsf(rm26_norm(rm26_sub(d, k)) - g->knee_to_upper_m)));
    if (pose->closure_error_m > RM26_LEG_CLOSURE_TOL_M) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    /* Differentiate |E + EA - B|^2 = BA^2, EA rotates by phi:
     * phi_alpha = -BA dot perp(E) / (BA dot perp(EA))
     * phi_beta  =  BA dot perp(B) / (BA dot perp(EA)).
     * KW has the same angular derivative as EA through the parallelogram. */
    denominator = rm26_dot(ba, rm26_perp(ea));
    if (fabsf(denominator) <= RM26_LEG_SINGULAR_REL
        * g->coupler_length_m * g->long_link_to_coupler_m) {
        return RM26_LEG_ERR_SINGULAR;
    }
    phi1 = -rm26_dot(ba, rm26_perp(e)) / denominator;
    phi2 = rm26_dot(ba, rm26_perp(b)) / denominator;
    j1 = rm26_add(rm26_perp(k), rm26_scale(rm26_perp(kw), phi1));
    j2 = rm26_scale(rm26_perp(kw), phi2);
    j1.x *= g->cad_to_control_x_sign * scale1;
    j1.y *= g->cad_to_control_y_sign * scale1;
    j2.x *= g->cad_to_control_x_sign * scale2;
    j2.y *= g->cad_to_control_y_sign * scale2;
    determinant = rm26_cross(j1, j2);
    column_product = rm26_norm(j1) * rm26_norm(j2);
    if (column_product < RM26_LEG_LENGTH_EPS_M * RM26_LEG_LENGTH_EPS_M
        || fabsf(determinant) <= RM26_LEG_SINGULAR_REL * column_product) {
        return RM26_LEG_ERR_SINGULAR;
    }

    pose->wheel_x = g->cad_to_control_x_sign * w.x;
    pose->wheel_y = g->cad_to_control_y_sign * w.y;
    pose->length = rm26_norm(w);
    if (pose->length < RM26_LEG_LENGTH_EPS_M) return RM26_LEG_ERR_SINGULAR;
    pose->theta = atan2f(pose->wheel_y, pose->wheel_x);
    pose->jacobian[0] = j1.x; pose->jacobian[1] = j2.x;
    pose->jacobian[2] = j1.y; pose->jacobian[3] = j2.y;
    pose->input_angle[0] = alpha; pose->input_angle[1] = beta;
    pose->long_link_angle = atan2f(ea.y, ea.x);
    for (i = 0U; i < 4U; ++i) {
        if (!rm26_finite(pose->jacobian[i])) return RM26_LEG_ERR_INVALID_CONFIG;
    }
    velocity = rm26_add(rm26_scale(j1, motor_dq1), rm26_scale(j2, motor_dq2));
    *d_length = (pose->wheel_x * velocity.x + pose->wheel_y * velocity.y)
                / pose->length;
    *d_theta = (pose->wheel_x * velocity.y - pose->wheel_y * velocity.x)
               / (pose->length * pose->length);
    if (!rm26_finite(*d_length) || !rm26_finite(*d_theta)) {
        *d_length = 0.0f; *d_theta = 0.0f;
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    return RM26_LEG_OK;
}

rm26_leg_status_e rm26_leg_inverse(
    const rm26_leg_model_t *model, float target_length, float target_theta,
    float seed_motor_q1, float seed_motor_q2, float *motor_q1, float *motor_q2)
{
    const rm26_leg_geometry_t *g;
    const rm26_vec2_t origin = {0.0f, 0.0f};
    rm26_vec2_t target;
    float cosine, bend, best_cost = FLT_MAX;
    float best_q1 = 0.0f, best_q2 = 0.0f;
    uint8_t found = 0U, singular_seen = 0U;
    int8_t elbow, small_branch;
    if (motor_q1 == NULL || motor_q2 == NULL
        || !rm26_finite(target_length) || !rm26_finite(target_theta)
        || !rm26_finite(seed_motor_q1) || !rm26_finite(seed_motor_q2)
        || target_length <= RM26_LEG_LENGTH_EPS_M) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    if (!rm26_leg_model_is_configured(model)) return RM26_LEG_ERR_UNCONFIGURED;
    g = &model->geometry;
    if (target_length > g->hip_to_knee_m + g->knee_to_wheel_m
        || target_length < fabsf(g->hip_to_knee_m - g->knee_to_wheel_m)) {
        return RM26_LEG_ERR_OUT_OF_RANGE;
    }
    target = rm26_polar(target_length, target_theta);
    target.x *= g->cad_to_control_x_sign;
    target.y *= g->cad_to_control_y_sign;
    /* W = OK*u(alpha) + KW*u(gamma). Law of cosines gives two knees. */
    cosine = (target_length * target_length
              - g->hip_to_knee_m * g->hip_to_knee_m
              - g->knee_to_wheel_m * g->knee_to_wheel_m)
             / (2.0f * g->hip_to_knee_m * g->knee_to_wheel_m);
    cosine = fmaxf(-1.0f, fminf(1.0f, cosine));
    bend = acosf(cosine);
    for (elbow = -1; elbow <= 1; elbow += 2) {
        const float relative = (float)elbow * bend;
        const float alpha = atan2f(target.y, target.x)
            - atan2f(g->knee_to_wheel_m * sinf(relative),
                     g->hip_to_knee_m + g->knee_to_wheel_m * cosf(relative));
        const float phi = alpha + relative
            - g->long_link_upper_offset_rad - g->shank_wheel_offset_rad;
        const rm26_vec2_t e = rm26_polar(g->hip_to_thigh_pivot_m, alpha);
        const rm26_vec2_t a = rm26_add(e, rm26_polar(g->long_link_to_coupler_m, phi));
        for (small_branch = -1; small_branch <= 1; small_branch += 2) {
            rm26_vec2_t b;
            rm26_leg_pose_t pose;
            float q1, q2, d_length, d_theta, cost, error;
            rm26_leg_status_e status = rm26_circle(
                origin, g->hip_to_small_end_m, a,
                g->coupler_length_m, small_branch, &b);
            if (status != RM26_LEG_OK) {
                if (status == RM26_LEG_ERR_SINGULAR) singular_seen = 1U;
                continue;
            }
            if (!rm26_to_motor(&model->input[0], alpha, seed_motor_q1, &q1)
                || !rm26_to_motor(&model->input[1], atan2f(b.y, b.x),
                                  seed_motor_q2, &q2)) continue;
            status = rm26_leg_solve(model, q1, q2, 0.0f, 0.0f,
                                    &pose, &d_length, &d_theta);
            if (status != RM26_LEG_OK) {
                if (status == RM26_LEG_ERR_SINGULAR) singular_seen = 1U;
                continue;
            }
            error = hypotf(pose.wheel_x
                           - g->cad_to_control_x_sign * target.x,
                           pose.wheel_y - g->cad_to_control_y_sign * target.y);
            if (error > RM26_LEG_CLOSURE_TOL_M) continue;
            cost = (q1 - seed_motor_q1) * (q1 - seed_motor_q1)
                   + (q2 - seed_motor_q2) * (q2 - seed_motor_q2);
            if (!found || cost < best_cost) {
                found = 1U; best_cost = cost; best_q1 = q1; best_q2 = q2;
            }
        }
    }
    if (!found) return singular_seen ? RM26_LEG_ERR_SINGULAR : RM26_LEG_ERR_OUT_OF_RANGE;
    *motor_q1 = best_q1; *motor_q2 = best_q2;
    return RM26_LEG_OK;
}

rm26_leg_status_e rm26_leg_vmc(
    const rm26_leg_model_t *model, const rm26_leg_pose_t *pose,
    float force_radial, float torque_about_hip, float motor_torque[2])
{
    float fx, fy, t0, t1;
    uint8_t i;
    if (motor_torque == NULL) return RM26_LEG_ERR_INVALID_CONFIG;
    motor_torque[0] = 0.0f; motor_torque[1] = 0.0f;
    if (!rm26_leg_model_is_configured(model)) return RM26_LEG_ERR_UNCONFIGURED;
    if (pose == NULL || !rm26_finite(pose->length)
        || pose->length < RM26_LEG_LENGTH_EPS_M
        || !rm26_finite(pose->wheel_x) || !rm26_finite(pose->wheel_y)
        || !rm26_finite(force_radial) || !rm26_finite(torque_about_hip)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }
    for (i = 0U; i < 4U; ++i) {
        if (!rm26_finite(pose->jacobian[i])) return RM26_LEG_ERR_INVALID_CONFIG;
    }
    fx = force_radial * pose->wheel_x / pose->length
         - torque_about_hip * pose->wheel_y / (pose->length * pose->length);
    fy = force_radial * pose->wheel_y / pose->length
         + torque_about_hip * pose->wheel_x / (pose->length * pose->length);
    t0 = pose->jacobian[0] * fx + pose->jacobian[2] * fy;
    t1 = pose->jacobian[1] * fx + pose->jacobian[3] * fy;
    if (!rm26_finite(t0) || !rm26_finite(t1)) return RM26_LEG_ERR_INVALID_CONFIG;
    motor_torque[0] = t0; motor_torque[1] = t1;
    return RM26_LEG_OK;
}

float rm26_leg_torque_command(
    const rm26_leg_model_t *model, uint8_t channel, float motor_torque)
{
    if (!rm26_leg_model_is_configured(model) || channel > 1U
        || !rm26_finite(motor_torque)) return 0.0f;
    return model->input[channel].torque_command_sign * motor_torque;
}
