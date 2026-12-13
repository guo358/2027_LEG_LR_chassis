#include "rm26_leg_parameters.h"

#include <stddef.h>

/*
 * 当前仓库没有该实车闭链的铰点坐标或 q1/q2 -> 轮心标定数据。
 *
 * 因此这里有意保持未配置状态。不得复制开源说明中的尺寸或沿用旧
 * 二连杆的 LEG_L1/LEG_L2 作为占位数据。模型未配置时，底盘控制回路
 * 会保持腿部零力矩。
 *
 * 填入真实数据时，四个 input 和左右两侧 linkage 都必须标定。
 */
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
            .q1_axis = NULL,
            .q2_axis = NULL,
            .wheel_x_table = NULL,
            .wheel_y_table = NULL,
            .q1_count = 0U,
            .q2_count = 0U,
            .configured = 0U,
        },
    },
    .right = {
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
            .q1_axis = NULL,
            .q2_axis = NULL,
            .wheel_x_table = NULL,
            .wheel_y_table = NULL,
            .q1_count = 0U,
            .q2_count = 0U,
            .configured = 0U,
        },
    },
};
