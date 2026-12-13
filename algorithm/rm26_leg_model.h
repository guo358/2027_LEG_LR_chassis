#ifndef RM26_LEG_MODEL_H
#define RM26_LEG_MODEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RM26 串联腿等效模型。
 *
 * 机械拓扑：
 *   两个髋输入 q1/q2
 *     -> 九速链和同轴双输出
 *     -> 双主动上连杆、辅助连杆和刚性大腿组成的闭链
 *     -> 小腿与轮端
 *
 * q1/q2 不是“两段连杆的绝对角”。模型直接在髋输入空间中定义标定表，
 * 表中每个节点记录轮心相对髋轴的平面坐标，因此可以包含上部闭链和
 * 下部串联约束产生的全部非线性。
 *
 * 坐标约定与底盘状态计算保持一致：
 *   +x：车尾方向
 *   +y：竖直向下
 *   theta = atan2(y, x)，竖直向下约为 +pi/2。
 */

typedef enum
{
    RM26_LEG_OK = 0,
    RM26_LEG_ERR_UNCONFIGURED = -1,
    RM26_LEG_ERR_INVALID_CONFIG = -2,
    RM26_LEG_ERR_OUT_OF_RANGE = -3,
    RM26_LEG_ERR_SINGULAR = -4,
    RM26_LEG_ERR_NO_CONVERGE = -5
} rm26_leg_status_e;

/*
 * 电机原始角到髋输入等效角的单轴标定：
 *   q_hip = offset_rad + direction * transmission_ratio * q_motor
 *
 * transmission_ratio 包括九速链和电机侧到髋输入轴的全部传动。
 * 左右腿、q1/q2 两路必须分别标定。
 */
typedef struct
{
    float offset_rad;
    float direction;
    float transmission_ratio;
    uint8_t configured;
} rm26_leg_input_calibration_t;

/*
 * 双输入闭链标定面。
 *
 * 每个采样点是一组 (q1, q2) -> (wheel_x, wheel_y)，坐标采用 CAD
 * 坐标系并以米为单位。模型使用二维薄板样条穿过全部采样点，再通过
 * 解析导数的牛顿迭代求逆。该表示不设置 q1/q2 的采样区间边界，
 * 标定区间外采用同一连续曲面外推。
 */
#define RM26_LEG_MAX_CALIBRATION_POINTS 12U
#define RM26_LEG_SPLINE_TERM_COUNT \
    (RM26_LEG_MAX_CALIBRATION_POINTS + 3U)

typedef struct
{
    const float *q1_points;
    const float *q2_points;
    const float *wheel_x_points;
    const float *wheel_y_points;
    uint16_t point_count;
    uint8_t configured;
} rm26_leg_calibration_t;

typedef struct
{
    rm26_leg_calibration_t calibration;
    rm26_leg_input_calibration_t input[2];
    float center_q1;
    float center_q2;
    /* [RBF weights..., affine constant, d/dq1, d/dq2] */
    float coefficients_x[RM26_LEG_SPLINE_TERM_COUNT];
    float coefficients_y[RM26_LEG_SPLINE_TERM_COUNT];
    /* 初始化期使用，避免把约 1 KB 的线性方程工作区放到任务栈上。 */
    float solver_matrix[RM26_LEG_SPLINE_TERM_COUNT]
                        [RM26_LEG_SPLINE_TERM_COUNT + 2U];
    uint8_t valid;
} rm26_leg_model_t;

typedef struct
{
    float wheel_x;
    float wheel_y;
    float length;
    float theta;
    /* J = [[d_x/d_q1, d_x/d_q2], [d_y/d_q1, d_y/d_q2]] */
    float jacobian[4];
} rm26_leg_pose_t;

rm26_leg_status_e rm26_leg_model_init(
    rm26_leg_model_t *model,
    const rm26_leg_calibration_t *calibration,
    const rm26_leg_input_calibration_t *input_q1,
    const rm26_leg_input_calibration_t *input_q2);

uint8_t rm26_leg_model_is_configured(const rm26_leg_model_t *model);

rm26_leg_status_e rm26_leg_solve(
    const rm26_leg_model_t *model,
    float motor_q1,
    float motor_q2,
    float motor_dq1,
    float motor_dq2,
    rm26_leg_pose_t *pose,
    float *d_length,
    float *d_theta);

rm26_leg_status_e rm26_leg_inverse(
    const rm26_leg_model_t *model,
    float target_length,
    float target_theta,
    float seed_motor_q1,
    float seed_motor_q2,
    float *motor_q1,
    float *motor_q2);

/*
 * VMC 力映射：输入沿虚拟腿方向的 F、绕髋轴的 Tp，输出两路
 * 关节电机坐标系下的力矩。静摩擦、重力和气弹簧前馈不在本函数内。
 */
rm26_leg_status_e rm26_leg_vmc(
    const rm26_leg_model_t *model,
    const rm26_leg_pose_t *pose,
    float force_radial,
    float torque_about_hip,
    float motor_torque[2]);

#ifdef __cplusplus
}
#endif

#endif
