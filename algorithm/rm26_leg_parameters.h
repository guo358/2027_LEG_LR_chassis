#ifndef RM26_LEG_PARAMETERS_H
#define RM26_LEG_PARAMETERS_H

#include "rm26_leg_model.h"

typedef struct
{
    /* Right: input[0] = back 0x001 / thigh; input[1] = ahead 0x002 /
     * small link. Encoder-zero offsets and CAN signs are independent. */
    rm26_leg_input_mapping_t input[2];
    rm26_leg_geometry_t linkage;
} rm26_leg_side_parameters_t;

typedef struct
{
    rm26_leg_side_parameters_t left;
    rm26_leg_side_parameters_t right;
} rm26_leg_robot_parameters_t;

extern const rm26_leg_robot_parameters_t g_rm26_leg_robot_parameters;

#endif
