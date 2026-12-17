#ifndef RM26_LEG_MODEL_H
#define RM26_LEG_MODEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * CAD closed chain (lengths in metres, angles in radians):
 * O: common hip, E: thigh/long-link pivot, K: knee, W: wheel.
 * O-B-A-E-O: small input / coupler / ternary long link / thigh.
 * E-C-D-K-E: non-crossed parallelogram, with C on the long link,
 * D on the shank. EA->EC and KD->KW are fixed directed angles.
 * Model q1 is the OE/thigh geometric input and q2 is the OB geometric input.
 * Right: q1=ahead 0x002, q2=back 0x001. Left mechanical geometry:
 * q1=ahead 0x003, q2=back 0x004; left encoder mapping awaits calibration.
 * Callers pass motors in model order.
 * Geometry: assembly XY, rotation about assembly +Z.
 * Output axes: selected explicitly by cad_to_control_*_sign.
 */
typedef enum
{
    RM26_LEG_OK = 0,
    RM26_LEG_ERR_UNCONFIGURED = -1,
    RM26_LEG_ERR_INVALID_CONFIG = -2,
    RM26_LEG_ERR_OUT_OF_RANGE = -3,
    RM26_LEG_ERR_SINGULAR = -4,
    RM26_LEG_ERR_NO_CONVERGE = -5, /* retained for existing telemetry */
    RM26_LEG_ERR_BRANCH = -6
} rm26_leg_status_e;

typedef struct
{
    /* Absolute CAD input angle = offset + direction * ratio * encoder. */
    float offset_rad;
    float direction;
    float transmission_ratio; /* driven angle / encoder angle */
    /* CAN command for positive encoder-coordinate generalized torque. */
    float torque_command_sign;
    float motor_min_rad;
    float motor_max_rad;
    uint8_t limits_enabled; /* physical limits are not yet measured */
    uint8_t configured;
} rm26_leg_input_mapping_t;

typedef struct
{
    float hip_to_thigh_pivot_m;       /* OE */
    float hip_to_knee_m;              /* OK */
    float hip_to_small_end_m;         /* OB */
    float long_link_to_coupler_m;     /* EA */
    float coupler_length_m;           /* BA */
    float long_link_to_upper_m;       /* EC */
    float thigh_pivot_to_knee_m;      /* EK */
    float upper_link_length_m;        /* CD = EK */
    float knee_to_upper_m;            /* KD = EC */
    float knee_to_wheel_m;            /* KW */
    float long_link_upper_offset_rad; /* directed EA -> EC */
    float shank_wheel_offset_rad;     /* directed KD -> KW */
    float cad_to_control_x_sign;
    float cad_to_control_y_sign;
    /* sign(cross(B-E,A-E)), sign(cross(K-C,D-C)), from CAD pose. */
    int8_t closure_branch;
    int8_t upper_branch;
    uint8_t configured;
} rm26_leg_geometry_t;

typedef struct
{
    rm26_leg_geometry_t geometry;
    rm26_leg_input_mapping_t input[2];
    uint8_t valid;
} rm26_leg_model_t;

typedef struct
{
    float wheel_x;
    float wheel_y;
    float length;
    float theta;
    /* Derivatives with respect to RAW ENCODER angles.
     * J = [[dx/dmotor_q1, dx/dmotor_q2], [dy/dmotor_q1, dy/dmotor_q2]].
     * Direction, ratio and CAD/control axes are already included. */
    float jacobian[4];
    float input_angle[2]; /* model order: absolute CAD angles of OE and OB */
    float long_link_angle;
    float closure_error_m;
} rm26_leg_pose_t;

rm26_leg_status_e rm26_leg_model_init(
    rm26_leg_model_t *model,
    const rm26_leg_geometry_t *geometry,
    const rm26_leg_input_mapping_t *input_q1,
    const rm26_leg_input_mapping_t *input_q2);

uint8_t rm26_leg_model_is_configured(const rm26_leg_model_t *model);

rm26_leg_status_e rm26_leg_solve(
    const rm26_leg_model_t *model,
    float motor_q1, float motor_q2,
    float motor_dq1, float motor_dq2,
    rm26_leg_pose_t *pose, float *d_length, float *d_theta);

/* Closed-form inverse: enumerate candidates, check BOTH CAD branches,
 * unwrap near the encoder seed, apply optional limits and check FK.
 * Outputs are updated only when a valid solution has been found. */
rm26_leg_status_e rm26_leg_inverse(
    const rm26_leg_model_t *model,
    float target_length, float target_theta,
    float seed_motor_q1, float seed_motor_q2,
    float *motor_q1, float *motor_q2);

/* Encoder-coordinate generalized torque J^T*f. No CAN sign here.
 * Gravity/gas spring/friction bias forces are separate controllers. */
rm26_leg_status_e rm26_leg_vmc(
    const rm26_leg_model_t *model,
    const rm26_leg_pose_t *pose,
    float force_radial, float torque_about_hip,
    float motor_torque[2]);

/* Apply the existing test's CAN sign once, at the output boundary. */
float rm26_leg_torque_command(
    const rm26_leg_model_t *model, uint8_t channel, float motor_torque);

#ifdef __cplusplus
}
#endif

#endif
