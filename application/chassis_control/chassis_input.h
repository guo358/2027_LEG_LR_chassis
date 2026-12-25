#ifndef CHASSIS_INPUT_H
#define CHASSIS_INPUT_H
#include "CAN_receive.h"
#include "remote_control.h"

typedef enum {
    CHASSIS_INPUT_OFF, CHASSIS_INPUT_LOCAL, CHASSIS_INPUT_HOLD, CHASSIS_INPUT_CAN,
    CHASSIS_INPUT_HEIGHT, CHASSIS_INPUT_RL_SPIN
} chassis_input_source_t;

typedef struct {
    uint32_t ms, frames, age_ms;
    uint8_t left, right, online, can_online;
    int16_t right_y;
    float height_m;
    chassis_input_source_t source;
} chassis_input_status_t;
void chassis_input_status(chassis_input_status_t *out);

extern TwoBoardControlGimbal_t local_dr16_input, gimbal_can_input;
extern chassis_input_source_t chassis_selected_source;
extern float chassis_selected_height_m;
extern float chassis_selected_rl_height_m;
extern int8_t chassis_selected_spin_direction;
float chassis_input_rl_height_m(void);
void chassis_input_rl_height_reset(void);
uint32_t chassis_input_rl_jump_count(void);
void chassis_input_local_received(const RC_ctrl_t *rc);
void chassis_input_can_received(void);
void chassis_input_aux_received(void);
chassis_input_source_t chassis_input_current(void);
void chassis_input_select(TwoBoardControlGimbal_t *out);
#endif
