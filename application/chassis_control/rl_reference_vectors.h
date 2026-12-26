#ifndef RL_REFERENCE_VECTORS_H
#define RL_REFERENCE_VECTORS_H

#include "../../modol/wheel_leg_ai_delivery_R14_3150/03_validation/rl_reference_vectors_r14_3150.h"
#if RL_REF_OBS_DIM != 35 || RL_REF_ACT_DIM != 6 || RL_REF_NUM_CASES != 6
#error "Unexpected R14 boot reference dimensions"
#endif
#define RL_REFERENCE_COUNT RL_REF_NUM_CASES
#define rl_reference_input RL_REF_OBS
#define rl_reference_output RL_REF_ACT
#endif
