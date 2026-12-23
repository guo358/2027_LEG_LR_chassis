#include "rm26_leg_parameters.h"

/*
 * Source: 仿真参数/右腿_关键运动学参数候选.json, 10mm右侧.
 * Assembly XY axes; fixed reference 髋关节0.2.1短连杆-1.
 * Axis-centre distances rounded from the report to 85/185/103/50/100/225
 * mm; the rigid directed angles are +155 and -155 degrees.
 * This is a geometric mechanism, with no sampled q->position fitting.
 *
 * Confirmed from the CAD reference-pose observation:
 * 0x001 raw encoder = -0.453002 rad, 0x002 raw encoder = 1.701571 rad
 * (user-confirmed CAD reference pose, zero-torque observation).
 * The confirmed physical positive rotation is counter-clockwise when viewed
 * from the mechanical/CAD side, corresponding to the positive CAD +Z angle.
 * Therefore both encoder-to-CAD-geometry directions are +1.0.  The chain
 * ratio remains 1:1.
 * Model input order is geometric OE/OB, i.e. ahead 0x002/back 0x001 for the
 * confirmed right-leg motor arrangement. Offsets below map those raw readings
 * to the CAD reference OE/OB angles;
 * they are geometric zero offsets, not sampled-position fitting parameters.
 * Later tests change these parameters rather than re-fit geometry.
 * Output x = assembly X, output y = assembly Y.  The previous -Y mirror
 * produced the opposite physical wheel-height direction in the position test.
 * torque_command_sign=-1 retains the existing right-leg PID convention,
 * independently of the assumed positive ENCODER angle direction.
 */
const rm26_leg_robot_parameters_t g_rm26_leg_robot_parameters = {
    /* 10mm left CAD: q1=OE/back 0x004, q2=OB/ahead 0x003.
     * Reference offsets and positive encoder directions are provisional;
     * keep formal control disabled until geometry and torque signs are verified. */
    .left = {
        .input = {
            { .offset_rad = 0.37709124955f, .direction = 1.0f,
              .transmission_ratio = 1.0f, .torque_command_sign = 0.0f,
              .configured = 0U }, /* OE: raw reference -0.433166 */
            { .offset_rad = -1.0611171701f, .direction = 1.0f,
              .transmission_ratio = 1.0f, .torque_command_sign = 0.0f,
              .configured = 0U }, /* OB: raw reference -1.482224 */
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
            .long_link_upper_offset_rad = -2.70526034059f,
            .shank_wheel_offset_rad = 2.70526034059f,
            .cad_to_control_x_sign = 1.0f,
            .cad_to_control_y_sign = 1.0f,
            .closure_branch = 1,
            .upper_branch = 1,
            .configured = 1U,
        },
    },
    .right = {
        .input = {
            {
                .offset_rad = -4.80342344118f, /* OE: thigh, ahead 0x002 */
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .torque_command_sign = -1.0f,
                .motor_min_rad = 0.0f,
                .motor_max_rad = 0.0f,
                .limits_enabled = 0U,
                .configured = 1U,
            },
            {
                .offset_rad = -0.16531381334f, /* OB-side input, back 0x001 */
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
            .cad_to_control_y_sign = 1.0f,
            .closure_branch = -1,
            .upper_branch = -1,
            .configured = 1U,
        },
    },
};
