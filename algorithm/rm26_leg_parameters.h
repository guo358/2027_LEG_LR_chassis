#ifndef RM26_LEG_PARAMETERS_H
#define RM26_LEG_PARAMETERS_H

#include "rm26_leg_model.h"

typedef struct
{
    /*
     * input[0] 和 input[1] 分别对应 RM26 的两路髋输入。
     * 必须由实物标定确认，不能默认电机A就是q1。
     */
    rm26_leg_input_calibration_t input[2];
    rm26_leg_calibration_t linkage;
} rm26_leg_side_parameters_t;

typedef struct
{
    rm26_leg_side_parameters_t left;
    rm26_leg_side_parameters_t right;
} rm26_leg_robot_parameters_t;

extern const rm26_leg_robot_parameters_t g_rm26_leg_robot_parameters;

#endif
