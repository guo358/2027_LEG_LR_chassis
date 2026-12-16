#include "rm26_leg_parameters.h"

/*
 * Source: 仿真参数/右腿_关键运动学参数候选.json, 10mm右侧.
 * Assembly XY axes; fixed reference 髋关节0.2.1短连杆-1.
 * Axis-centre distances rounded from the report to 85/185/103/50/100/225
 * mm; the rigid directed angles are +155 and -155 degrees.
 * This is a geometric mechanism, with no sampled q->position fitting.
 *
 * Provisional convention requested for initial testing:
 * both encoders read ZERO at the CAD reference pose; positive encoder
 * rotation is CAD +Z rotation; 22:22 chain ratio = 1.
 * Offsets below are CAD reference OE/OB angles, NOT learned offsets.
 * Later tests change these parameters rather than re-fit geometry.
 * Output x = assembly X, output y = -assembly Y (positive down).
 * torque_command_sign=-1 retains the existing right-leg PID convention,
 * independently of the assumed positive ENCODER angle direction.
 */
const rm26_leg_robot_parameters_t g_rm26_leg_robot_parameters = {
    /* No verified left-side CAD/encoder mapping has been supplied. */
    .left = {0},
    .right = {
        .input = {
            {
                .offset_rad = -3.10185244118f, /* OE: thigh, back 0x001 */
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .torque_command_sign = -1.0f,
                .motor_min_rad = 0.0f,
                .motor_max_rad = 0.0f,
                .limits_enabled = 0U,
                .configured = 1U,
            },
            {
                .offset_rad = -0.61831581334f, /* OB: small, ahead 0x002 */
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .torque_command_sign = -1.0f,
                .motor_min_rad = 0.0f,
                .motor_max_rad = 0.0f,
                .limits_enabled = 0U,
                .configured = 1U,
            },
        },
        .linkage = {
            .hip_to_thigh_pivot_m = 0.085f,
            .hip_to_knee_m = 0.185f,
            .hip_to_small_end_m = 0.085f,
            .long_link_to_coupler_m = 0.103f,
            .coupler_length_m = 0.103f,
            .long_link_to_upper_m = 0.050f,
            .thigh_pivot_to_knee_m = 0.100f,
            .upper_link_length_m = 0.100f,
            .knee_to_upper_m = 0.050f,
            .knee_to_wheel_m = 0.225f,
            .long_link_upper_offset_rad = 2.70526034059f,
            .shank_wheel_offset_rad = -2.70526034059f,
            .cad_to_control_x_sign = 1.0f,
            .cad_to_control_y_sign = -1.0f,
            .closure_branch = -1,
            .upper_branch = -1,
            .configured = 1U,
        },
    },
};
