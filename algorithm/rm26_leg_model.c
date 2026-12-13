#include "rm26_leg_model.h"

#include <math.h>
#include <stddef.h>

#define RM26_LEG_INPUT_RATIO_EPSILON 1.0e-6f
#define RM26_LEG_POSE_EPSILON 1.0e-6f
#define RM26_LEG_RANGE_EPSILON 1.0e-6f
#define RM26_LEG_INVERSE_TOLERANCE_M 1.0e-4f
#define RM26_LEG_INVERSE_MAX_ITERATIONS 16U

static uint8_t rm26_leg_is_finite(float value)
{
    return (uint8_t)((value == value) && (value < 3.402823466e+38f)
                     && (value > -3.402823466e+38f));
}

static uint8_t rm26_leg_axis_is_valid(const float *axis, uint16_t count)
{
    uint16_t i;

    if (axis == NULL || count < 2U) {
        return 0U;
    }

    for (i = 0U; i < count; ++i) {
        if (!rm26_leg_is_finite(axis[i])) {
            return 0U;
        }
        if (i > 0U && axis[i] <= axis[i - 1U]) {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t rm26_leg_input_is_valid(
    const rm26_leg_input_calibration_t *input)
{
    if (input == NULL || input->configured == 0U) {
        return 0U;
    }
    if (!rm26_leg_is_finite(input->offset_rad)
        || !rm26_leg_is_finite(input->direction)
        || !rm26_leg_is_finite(input->transmission_ratio)) {
        return 0U;
    }
    if (fabsf(input->direction) < RM26_LEG_INPUT_RATIO_EPSILON
        || fabsf(input->transmission_ratio) < RM26_LEG_INPUT_RATIO_EPSILON) {
        return 0U;
    }

    return 1U;
}

static uint8_t rm26_leg_calibration_is_valid(
    const rm26_leg_calibration_t *calibration)
{
    uint32_t point_count;
    uint32_t i;

    if (calibration == NULL || calibration->configured == 0U) {
        return 0U;
    }
    if (!rm26_leg_axis_is_valid(calibration->q1_axis, calibration->q1_count)
        || !rm26_leg_axis_is_valid(calibration->q2_axis, calibration->q2_count)
        || calibration->wheel_x_table == NULL
        || calibration->wheel_y_table == NULL) {
        return 0U;
    }

    point_count = (uint32_t)calibration->q1_count
                  * (uint32_t)calibration->q2_count;
    for (i = 0U; i < point_count; ++i) {
        if (!rm26_leg_is_finite(calibration->wheel_x_table[i])
            || !rm26_leg_is_finite(calibration->wheel_y_table[i])) {
            return 0U;
        }
    }

    return 1U;
}

static rm26_leg_status_e rm26_leg_find_interval(
    const float *axis,
    uint16_t count,
    float value,
    uint16_t *index,
    float *fraction)
{
    uint16_t i;

    if (!rm26_leg_is_finite(value)) {
        return RM26_LEG_ERR_OUT_OF_RANGE;
    }
    if (value < axis[0] - RM26_LEG_RANGE_EPSILON
        || value > axis[count - 1U] + RM26_LEG_RANGE_EPSILON) {
        return RM26_LEG_ERR_OUT_OF_RANGE;
    }

    if (value <= axis[0]) {
        *index = 0U;
        *fraction = 0.0f;
        return RM26_LEG_OK;
    }

    for (i = 0U; i + 1U < count; ++i) {
        if (value <= axis[i + 1U]) {
            const float span = axis[i + 1U] - axis[i];
            *index = i;
            *fraction = (value - axis[i]) / span;
            if (*fraction < 0.0f) {
                *fraction = 0.0f;
            } else if (*fraction > 1.0f) {
                *fraction = 1.0f;
            }
            return RM26_LEG_OK;
        }
    }

    *index = (uint16_t)(count - 2U);
    *fraction = 1.0f;
    return RM26_LEG_OK;
}

static rm26_leg_status_e rm26_leg_forward_hip(
    const rm26_leg_calibration_t *calibration,
    float q1,
    float q2,
    rm26_leg_pose_t *pose)
{
    uint16_t i1;
    uint16_t i2;
    uint32_t row0;
    uint32_t row1;
    uint16_t columns;
    float u;
    float v;
    float x00;
    float x01;
    float x10;
    float x11;
    float y00;
    float y01;
    float y10;
    float y11;
    float dq1;
    float dq2;
    float length_sq;
    rm26_leg_status_e status;

    if (pose == NULL) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    status = rm26_leg_find_interval(
        calibration->q1_axis, calibration->q1_count, q1, &i1, &u);
    if (status != RM26_LEG_OK) {
        return status;
    }
    status = rm26_leg_find_interval(
        calibration->q2_axis, calibration->q2_count, q2, &i2, &v);
    if (status != RM26_LEG_OK) {
        return status;
    }

    columns = calibration->q2_count;
    row0 = (uint32_t)i1 * (uint32_t)columns;
    row1 = (uint32_t)(i1 + 1U) * (uint32_t)columns;

    x00 = calibration->wheel_x_table[row0 + i2];
    x01 = calibration->wheel_x_table[row0 + i2 + 1U];
    x10 = calibration->wheel_x_table[row1 + i2];
    x11 = calibration->wheel_x_table[row1 + i2 + 1U];
    y00 = calibration->wheel_y_table[row0 + i2];
    y01 = calibration->wheel_y_table[row0 + i2 + 1U];
    y10 = calibration->wheel_y_table[row1 + i2];
    y11 = calibration->wheel_y_table[row1 + i2 + 1U];

    pose->wheel_x = (1.0f - u) * (1.0f - v) * x00
                    + (1.0f - u) * v * x01
                    + u * (1.0f - v) * x10
                    + u * v * x11;
    pose->wheel_y = (1.0f - u) * (1.0f - v) * y00
                    + (1.0f - u) * v * y01
                    + u * (1.0f - v) * y10
                    + u * v * y11;

    dq1 = calibration->q1_axis[i1 + 1U] - calibration->q1_axis[i1];
    dq2 = calibration->q2_axis[i2 + 1U] - calibration->q2_axis[i2];
    pose->jacobian[0] = ((1.0f - v) * (x10 - x00) + v * (x11 - x01)) / dq1;
    pose->jacobian[1] = ((1.0f - u) * (x01 - x00) + u * (x11 - x10)) / dq2;
    pose->jacobian[2] = ((1.0f - v) * (y10 - y00) + v * (y11 - y01)) / dq1;
    pose->jacobian[3] = ((1.0f - u) * (y01 - y00) + u * (y11 - y10)) / dq2;

    length_sq = pose->wheel_x * pose->wheel_x
                + pose->wheel_y * pose->wheel_y;
    if (length_sq < RM26_LEG_POSE_EPSILON * RM26_LEG_POSE_EPSILON) {
        return RM26_LEG_ERR_SINGULAR;
    }

    pose->length = sqrtf(length_sq);
    pose->theta = atan2f(pose->wheel_y, pose->wheel_x);
    return RM26_LEG_OK;
}

static float rm26_leg_motor_to_hip(
    const rm26_leg_input_calibration_t *input,
    float motor_angle)
{
    return input->offset_rad
           + input->direction * input->transmission_ratio * motor_angle;
}

static float rm26_leg_hip_to_motor(
    const rm26_leg_input_calibration_t *input,
    float hip_angle)
{
    return (hip_angle - input->offset_rad)
           / (input->direction * input->transmission_ratio);
}

rm26_leg_status_e rm26_leg_model_init(
    rm26_leg_model_t *model,
    const rm26_leg_calibration_t *calibration,
    const rm26_leg_input_calibration_t *input_q1,
    const rm26_leg_input_calibration_t *input_q2)
{
    if (model == NULL || calibration == NULL || input_q1 == NULL
        || input_q2 == NULL) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    model->calibration = *calibration;
    model->input[0] = *input_q1;
    model->input[1] = *input_q2;
    model->valid = 0U;

    if (!rm26_leg_calibration_is_valid(&model->calibration)
        || !rm26_leg_input_is_valid(&model->input[0])
        || !rm26_leg_input_is_valid(&model->input[1])) {
        return RM26_LEG_ERR_UNCONFIGURED;
    }

    model->valid = 1U;
    return RM26_LEG_OK;
}

uint8_t rm26_leg_model_is_configured(const rm26_leg_model_t *model)
{
    return (uint8_t)(model != NULL && model->valid != 0U);
}

rm26_leg_status_e rm26_leg_solve(
    const rm26_leg_model_t *model,
    float motor_q1,
    float motor_q2,
    float motor_dq1,
    float motor_dq2,
    rm26_leg_pose_t *pose,
    float *d_length,
    float *d_theta)
{
    float hip_q1;
    float hip_q2;
    float dx;
    float dy;
    float length_sq;
    rm26_leg_status_e status;

    if (!rm26_leg_model_is_configured(model) || pose == NULL
        || d_length == NULL || d_theta == NULL
        || !rm26_leg_is_finite(motor_q1)
        || !rm26_leg_is_finite(motor_q2)
        || !rm26_leg_is_finite(motor_dq1)
        || !rm26_leg_is_finite(motor_dq2)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    hip_q1 = rm26_leg_motor_to_hip(&model->input[0], motor_q1);
    hip_q2 = rm26_leg_motor_to_hip(&model->input[1], motor_q2);
    status = rm26_leg_forward_hip(&model->calibration, hip_q1, hip_q2, pose);
    if (status != RM26_LEG_OK) {
        return status;
    }

    dx = motor_dq1 * model->input[0].direction
         * model->input[0].transmission_ratio * pose->jacobian[0]
         + motor_dq2 * model->input[1].direction
         * model->input[1].transmission_ratio * pose->jacobian[1];
    dy = motor_dq1 * model->input[0].direction
         * model->input[0].transmission_ratio * pose->jacobian[2]
         + motor_dq2 * model->input[1].direction
         * model->input[1].transmission_ratio * pose->jacobian[3];

    length_sq = pose->wheel_x * pose->wheel_x
                + pose->wheel_y * pose->wheel_y;
    *d_length = (pose->wheel_x * dx + pose->wheel_y * dy) / pose->length;
    *d_theta = (pose->wheel_x * dy - pose->wheel_y * dx) / length_sq;
    return RM26_LEG_OK;
}

rm26_leg_status_e rm26_leg_inverse(
    const rm26_leg_model_t *model,
    float target_length,
    float target_theta,
    float seed_motor_q1,
    float seed_motor_q2,
    float *motor_q1,
    float *motor_q2)
{
    float target_x;
    float target_y;
    float q1;
    float q2;
    uint8_t iteration;

    if (!rm26_leg_model_is_configured(model) || motor_q1 == NULL
        || motor_q2 == NULL || target_length < RM26_LEG_POSE_EPSILON
        || !rm26_leg_is_finite(target_length)
        || !rm26_leg_is_finite(target_theta)
        || !rm26_leg_is_finite(seed_motor_q1)
        || !rm26_leg_is_finite(seed_motor_q2)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    target_x = target_length * cosf(target_theta);
    target_y = target_length * sinf(target_theta);
    q1 = rm26_leg_motor_to_hip(&model->input[0], seed_motor_q1);
    q2 = rm26_leg_motor_to_hip(&model->input[1], seed_motor_q2);

    for (iteration = 0U; iteration < RM26_LEG_INVERSE_MAX_ITERATIONS;
         ++iteration) {
        float error_x;
        float error_y;
        float determinant;
        float determinant_scale;
        float delta_q1;
        float delta_q2;
        rm26_leg_pose_t pose;
        rm26_leg_status_e status = rm26_leg_forward_hip(
            &model->calibration, q1, q2, &pose);

        if (status != RM26_LEG_OK) {
            return status;
        }

        error_x = target_x - pose.wheel_x;
        error_y = target_y - pose.wheel_y;
        if (sqrtf(error_x * error_x + error_y * error_y)
            < RM26_LEG_INVERSE_TOLERANCE_M) {
            *motor_q1 = rm26_leg_hip_to_motor(&model->input[0], q1);
            *motor_q2 = rm26_leg_hip_to_motor(&model->input[1], q2);
            return RM26_LEG_OK;
        }

        determinant = pose.jacobian[0] * pose.jacobian[3]
                      - pose.jacobian[1] * pose.jacobian[2];
        determinant_scale = fabsf(pose.jacobian[0] * pose.jacobian[3])
                            + fabsf(pose.jacobian[1] * pose.jacobian[2])
                            + RM26_LEG_POSE_EPSILON;
        if (fabsf(determinant) < 1.0e-6f * determinant_scale) {
            return RM26_LEG_ERR_SINGULAR;
        }

        delta_q1 = (pose.jacobian[3] * error_x
                    - pose.jacobian[1] * error_y) / determinant;
        delta_q2 = (-pose.jacobian[2] * error_x
                    + pose.jacobian[0] * error_y) / determinant;

        /*
         * 限制单次 Newton 步长，避免标定表稀疏时越过其他闭链分支。
         * 该限制属于数值算法参数，不是机械尺寸。
         */
        if (delta_q1 > 0.35f) {
            delta_q1 = 0.35f;
        } else if (delta_q1 < -0.35f) {
            delta_q1 = -0.35f;
        }
        if (delta_q2 > 0.35f) {
            delta_q2 = 0.35f;
        } else if (delta_q2 < -0.35f) {
            delta_q2 = -0.35f;
        }

        q1 += delta_q1;
        q2 += delta_q2;
    }

    return RM26_LEG_ERR_NO_CONVERGE;
}

rm26_leg_status_e rm26_leg_vmc(
    const rm26_leg_model_t *model,
    const rm26_leg_pose_t *pose,
    float force_radial,
    float torque_about_hip,
    float motor_torque[2])
{
    float radial_x;
    float radial_y;
    float tangential_x;
    float tangential_y;
    float cartesian_force_x;
    float cartesian_force_y;
    float hip_torque[2];

    if (!rm26_leg_model_is_configured(model) || pose == NULL
        || motor_torque == NULL || pose->length < RM26_LEG_POSE_EPSILON
        || !rm26_leg_is_finite(force_radial)
        || !rm26_leg_is_finite(torque_about_hip)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    radial_x = pose->wheel_x / pose->length;
    radial_y = pose->wheel_y / pose->length;
    tangential_x = -radial_y;
    tangential_y = radial_x;

    cartesian_force_x = radial_x * force_radial
                        + tangential_x * torque_about_hip / pose->length;
    cartesian_force_y = radial_y * force_radial
                        + tangential_y * torque_about_hip / pose->length;

    hip_torque[0] = pose->jacobian[0] * cartesian_force_x
                    + pose->jacobian[2] * cartesian_force_y;
    hip_torque[1] = pose->jacobian[1] * cartesian_force_x
                    + pose->jacobian[3] * cartesian_force_y;

    motor_torque[0] = hip_torque[0] * model->input[0].direction
                      * model->input[0].transmission_ratio;
    motor_torque[1] = hip_torque[1] * model->input[1].direction
                      * model->input[1].transmission_ratio;
    return RM26_LEG_OK;
}
