#include "rm26_leg_model.h"

#include <math.h>
#include <stddef.h>

#define RM26_LEG_INPUT_RATIO_EPSILON 1.0e-6f
#define RM26_LEG_POSE_EPSILON 1.0e-6f
#define RM26_LEG_RBF_R2_EPSILON 1.0e-12f
#define RM26_LEG_SPLINE_PIVOT_EPSILON 1.0e-8f
#define RM26_LEG_INVERSE_TOLERANCE_M 1.0e-4f
#define RM26_LEG_INVERSE_MAX_ITERATIONS 24U
#define RM26_LEG_INVERSE_MAX_STEP_RAD 0.50f

static uint8_t rm26_leg_is_finite(float value)
{
    return (uint8_t)((value == value) && (value < 3.402823466e+38f)
                     && (value > -3.402823466e+38f));
}

static float rm26_leg_rbf(float radius_sq)
{
    if (radius_sq < RM26_LEG_RBF_R2_EPSILON) {
        return 0.0f;
    }
    return 0.5f * radius_sq * logf(radius_sq);
}

static float rm26_leg_rbf_derivative_factor(float radius_sq)
{
    if (radius_sq < RM26_LEG_RBF_R2_EPSILON) {
        return 0.0f;
    }
    return logf(radius_sq) + 1.0f;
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
    uint16_t i;

    if (calibration == NULL || calibration->configured == 0U
        || calibration->point_count < 4U
        || calibration->point_count > RM26_LEG_MAX_CALIBRATION_POINTS
        || calibration->q1_points == NULL
        || calibration->q2_points == NULL
        || calibration->wheel_x_points == NULL
        || calibration->wheel_y_points == NULL) {
        return 0U;
    }

    for (i = 0U; i < calibration->point_count; ++i) {
        if (!rm26_leg_is_finite(calibration->q1_points[i])
            || !rm26_leg_is_finite(calibration->q2_points[i])
            || !rm26_leg_is_finite(calibration->wheel_x_points[i])
            || !rm26_leg_is_finite(calibration->wheel_y_points[i])) {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t rm26_leg_solve_linear_system(
    rm26_leg_model_t *model,
    uint16_t dimension)
{
    uint16_t i;
    uint16_t j;
    uint16_t row;
    uint16_t column;
    uint16_t pivot;
    const uint16_t rhs_column = dimension;
    float pivot_abs;
    float factor;
    float sum;

    for (column = 0U; column < dimension; ++column) {
        pivot = column;
        pivot_abs = fabsf(model->solver_matrix[pivot][column]);
        for (row = (uint16_t)(column + 1U); row < dimension; ++row) {
            const float candidate =
                fabsf(model->solver_matrix[row][column]);
            if (candidate > pivot_abs) {
                pivot = row;
                pivot_abs = candidate;
            }
        }
        if (pivot_abs < RM26_LEG_SPLINE_PIVOT_EPSILON) {
            return 0U;
        }

        if (pivot != column) {
            for (j = column; j < rhs_column + 2U; ++j) {
                const float temporary =
                    model->solver_matrix[column][j];
                model->solver_matrix[column][j] =
                    model->solver_matrix[pivot][j];
                model->solver_matrix[pivot][j] = temporary;
            }
        }

        for (row = (uint16_t)(column + 1U); row < dimension; ++row) {
            factor = model->solver_matrix[row][column]
                     / model->solver_matrix[column][column];
            for (j = column; j < rhs_column + 2U; ++j) {
                model->solver_matrix[row][j] -=
                    factor * model->solver_matrix[column][j];
            }
        }
    }

    for (i = (uint16_t)(dimension - 1U);; --i) {
        for (j = 0U; j < 2U; ++j) {
            sum = model->solver_matrix[i][rhs_column + j];
            for (column = (uint16_t)(i + 1U);
                 column < dimension; ++column) {
                sum -= model->solver_matrix[i][column]
                       * (j == 0U ? model->coefficients_x[column]
                                  : model->coefficients_y[column]);
            }
            if (j == 0U) {
                model->coefficients_x[i] =
                    sum / model->solver_matrix[i][i];
            } else {
                model->coefficients_y[i] =
                    sum / model->solver_matrix[i][i];
            }
        }
        if (i == 0U) {
            break;
        }
    }

    for (i = 0U; i < dimension; ++i) {
        if (!rm26_leg_is_finite(model->coefficients_x[i])
            || !rm26_leg_is_finite(model->coefficients_y[i])) {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t rm26_leg_build_spline(rm26_leg_model_t *model)
{
    uint16_t i;
    uint16_t j;
    uint16_t dimension;
    const uint16_t point_count = model->calibration.point_count;
    const uint16_t affine_offset = point_count;
    const uint16_t rhs_column = (uint16_t)(point_count + 3U);
    float center_q1 = 0.0f;
    float center_q2 = 0.0f;

    dimension = (uint16_t)(point_count + 3U);
    for (i = 0U; i < point_count; ++i) {
        center_q1 += model->calibration.q1_points[i];
        center_q2 += model->calibration.q2_points[i];
    }
    center_q1 /= (float)point_count;
    center_q2 /= (float)point_count;
    if (!rm26_leg_is_finite(center_q1)
        || !rm26_leg_is_finite(center_q2)) {
        return 0U;
    }

    model->center_q1 = center_q1;
    model->center_q2 = center_q2;
    for (i = 0U; i < RM26_LEG_SPLINE_TERM_COUNT; ++i) {
        for (j = 0U; j < RM26_LEG_SPLINE_TERM_COUNT + 2U; ++j) {
            model->solver_matrix[i][j] = 0.0f;
        }
        model->coefficients_x[i] = 0.0f;
        model->coefficients_y[i] = 0.0f;
    }

    for (i = 0U; i < point_count; ++i) {
        const float u1 =
            model->calibration.q1_points[i] - center_q1;
        const float u2 =
            model->calibration.q2_points[i] - center_q2;

        for (j = 0U; j < point_count; ++j) {
            const float du1 = u1
                - (model->calibration.q1_points[j] - center_q1);
            const float du2 = u2
                - (model->calibration.q2_points[j] - center_q2);
            model->solver_matrix[i][j] =
                rm26_leg_rbf(du1 * du1 + du2 * du2);
        }
        model->solver_matrix[i][affine_offset] = 1.0f;
        model->solver_matrix[i][affine_offset + 1U] = u1;
        model->solver_matrix[i][affine_offset + 2U] = u2;
        model->solver_matrix[i][rhs_column] =
            model->calibration.wheel_x_points[i];
        model->solver_matrix[i][rhs_column + 1U] =
            model->calibration.wheel_y_points[i];
    }

    for (j = 0U; j < point_count; ++j) {
        const float u1 =
            model->calibration.q1_points[j] - center_q1;
        const float u2 =
            model->calibration.q2_points[j] - center_q2;
        model->solver_matrix[affine_offset][j] = 1.0f;
        model->solver_matrix[affine_offset + 1U][j] = u1;
        model->solver_matrix[affine_offset + 2U][j] = u2;
    }

    return rm26_leg_solve_linear_system(model, dimension);
}

static rm26_leg_status_e rm26_leg_forward_hip(
    const rm26_leg_model_t *model,
    float q1,
    float q2,
    rm26_leg_pose_t *pose)
{
    uint16_t i;
    const uint16_t point_count = model->calibration.point_count;
    const uint16_t affine_offset = point_count;
    const float u1 = q1 - model->center_q1;
    const float u2 = q2 - model->center_q2;
    float x;
    float y;
    float dx_dq1;
    float dx_dq2;
    float dy_dq1;
    float dy_dq2;
    float length_sq;

    if (pose == NULL) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    x = model->coefficients_x[affine_offset]
        + model->coefficients_x[affine_offset + 1U] * u1
        + model->coefficients_x[affine_offset + 2U] * u2;
    y = model->coefficients_y[affine_offset]
        + model->coefficients_y[affine_offset + 1U] * u1
        + model->coefficients_y[affine_offset + 2U] * u2;
    dx_dq1 = model->coefficients_x[affine_offset + 1U];
    dx_dq2 = model->coefficients_x[affine_offset + 2U];
    dy_dq1 = model->coefficients_y[affine_offset + 1U];
    dy_dq2 = model->coefficients_y[affine_offset + 2U];

    for (i = 0U; i < point_count; ++i) {
        const float du1 =
            u1 - (model->calibration.q1_points[i] - model->center_q1);
        const float du2 =
            u2 - (model->calibration.q2_points[i] - model->center_q2);
        const float radius_sq = du1 * du1 + du2 * du2;
        const float basis = rm26_leg_rbf(radius_sq);
        const float derivative_factor =
            rm26_leg_rbf_derivative_factor(radius_sq);

        x += model->coefficients_x[i] * basis;
        y += model->coefficients_y[i] * basis;
        dx_dq1 += model->coefficients_x[i]
                  * du1 * derivative_factor;
        dx_dq2 += model->coefficients_x[i]
                  * du2 * derivative_factor;
        dy_dq1 += model->coefficients_y[i]
                  * du1 * derivative_factor;
        dy_dq2 += model->coefficients_y[i]
                  * du2 * derivative_factor;
    }

    if (!rm26_leg_is_finite(x) || !rm26_leg_is_finite(y)
        || !rm26_leg_is_finite(dx_dq1) || !rm26_leg_is_finite(dx_dq2)
        || !rm26_leg_is_finite(dy_dq1) || !rm26_leg_is_finite(dy_dq2)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
    }

    pose->wheel_x = x;
    pose->wheel_y = y;
    pose->jacobian[0] = dx_dq1;
    pose->jacobian[1] = dx_dq2;
    pose->jacobian[2] = dy_dq1;
    pose->jacobian[3] = dy_dq2;

    length_sq = x * x + y * y;
    if (length_sq < RM26_LEG_POSE_EPSILON * RM26_LEG_POSE_EPSILON) {
        return RM26_LEG_ERR_SINGULAR;
    }

    pose->length = sqrtf(length_sq);
    pose->theta = atan2f(y, x);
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
    if (!rm26_leg_build_spline(model)) {
        return RM26_LEG_ERR_INVALID_CONFIG;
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
    status = rm26_leg_forward_hip(model, hip_q1, hip_q2, pose);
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
        rm26_leg_pose_t pose;
        rm26_leg_status_e status =
            rm26_leg_forward_hip(model, q1, q2, &pose);
        float error_x;
        float error_y;
        float error_norm;
        float determinant;
        float determinant_scale;
        float delta_q1;
        float delta_q2;
        float step_scale;
        uint8_t accepted = 0U;

        if (status != RM26_LEG_OK) {
            return status;
        }

        error_x = target_x - pose.wheel_x;
        error_y = target_y - pose.wheel_y;
        error_norm = sqrtf(error_x * error_x + error_y * error_y);
        if (error_norm < RM26_LEG_INVERSE_TOLERANCE_M) {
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
         * 这是 Newton 单步的数值稳定措施，不是关节或采样 q 的范围限制。
         * 目标点没有 q 边界，后续仍可沿同一连续曲面外推。
         */
        if (delta_q1 > RM26_LEG_INVERSE_MAX_STEP_RAD) {
            delta_q1 = RM26_LEG_INVERSE_MAX_STEP_RAD;
        } else if (delta_q1 < -RM26_LEG_INVERSE_MAX_STEP_RAD) {
            delta_q1 = -RM26_LEG_INVERSE_MAX_STEP_RAD;
        }
        if (delta_q2 > RM26_LEG_INVERSE_MAX_STEP_RAD) {
            delta_q2 = RM26_LEG_INVERSE_MAX_STEP_RAD;
        } else if (delta_q2 < -RM26_LEG_INVERSE_MAX_STEP_RAD) {
            delta_q2 = -RM26_LEG_INVERSE_MAX_STEP_RAD;
        }

        step_scale = 1.0f;
        for (uint8_t line_search = 0U; line_search < 8U;
             ++line_search) {
            rm26_leg_pose_t candidate_pose;
            const float candidate_q1 = q1 + step_scale * delta_q1;
            const float candidate_q2 = q2 + step_scale * delta_q2;
            rm26_leg_status_e candidate_status =
                rm26_leg_forward_hip(
                    model, candidate_q1, candidate_q2, &candidate_pose);

            if (candidate_status == RM26_LEG_OK) {
                const float candidate_error_x =
                    target_x - candidate_pose.wheel_x;
                const float candidate_error_y =
                    target_y - candidate_pose.wheel_y;
                const float candidate_error_norm =
                    sqrtf(candidate_error_x * candidate_error_x
                          + candidate_error_y * candidate_error_y);
                if (candidate_error_norm < error_norm) {
                    q1 = candidate_q1;
                    q2 = candidate_q2;
                    accepted = 1U;
                    break;
                }
            }
            step_scale *= 0.5f;
        }

        if (!accepted) {
            return RM26_LEG_ERR_NO_CONVERGE;
        }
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
