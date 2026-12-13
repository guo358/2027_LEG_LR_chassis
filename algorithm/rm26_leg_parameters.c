#include "rm26_leg_parameters.h"

#include <stddef.h>

/*
 * 右腿闭链标定面。
 *
 * q1 为右后关节原始角，q2 为右前关节原始角。
 * 轮心坐标采用 CAD 坐标系：[+x 向后，+y 向下]，单位由 mm 换算为 m。
 * 每个二元组由标定文件与 CAD 姿态逐点对应：
 *
 *   (0, 200), (-306, 0), (306, 0), (190, 240),
 *   (-116, 190), (-160, 0), (0, -190), (115, -130) mm
 *
 * 坐标与尺寸文字冲突时以 CAD 坐标为准。标定面不再设置 q1/q2
 * 的矩形采样范围，模型在全部标定点之外继续按同一连续曲面外推。
 */
static const float right_q1_points[] = {
    -0.0387f,
     0.2007f,
    -0.5822f,
    -0.2857f,
     0.0344f,
     0.3586f,
     0.7309f,
     0.9405f,
};

static const float right_q2_points[] = {
    0.4991f,
    1.0369f,
    0.2527f,
    0.4470f,
    0.6328f,
    0.8311f,
    1.2674f,
    1.4380f,
};

static const float right_wheel_x_points_m[] = {
     0.000f,
    -0.306f,
     0.306f,
     0.190f,
    -0.116f,
    -0.160f,
     0.000f,
     0.115f,
};

static const float right_wheel_y_points_m[] = {
     0.200f,
     0.000f,
     0.000f,
     0.240f,
     0.190f,
     0.000f,
    -0.190f,
    -0.130f,
};

const rm26_leg_robot_parameters_t g_rm26_leg_robot_parameters = {
    .left = {
        .input = {
            {
                .offset_rad = 0.0f,
                .direction = 0.0f,
                .transmission_ratio = 0.0f,
                .configured = 0U,
            },
            {
                .offset_rad = 0.0f,
                .direction = 0.0f,
                .transmission_ratio = 0.0f,
                .configured = 0U,
            },
        },
        .linkage = {
            .q1_points = NULL,
            .q2_points = NULL,
            .wheel_x_points = NULL,
            .wheel_y_points = NULL,
            .point_count = 0U,
            .configured = 0U,
        },
    },
    .right = {
        /*
         * 标定文件的两列已经是关节原始角，固使用恒等输入映射。
         * 若以后确认 CAN 反馈为电机轴角而非关节输出角，只需在
         * transmission_ratio 中填写实际减速比。
         */
        .input = {
            {
                .offset_rad = 0.0f,
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .configured = 1U,
            },
            {
                .offset_rad = 0.0f,
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .configured = 1U,
            },
        },
        .linkage = {
            .q1_points = right_q1_points,
            .q2_points = right_q2_points,
            .wheel_x_points = right_wheel_x_points_m,
            .wheel_y_points = right_wheel_y_points_m,
            .point_count = 8U,
            .configured = 1U,
        },
    },
};
