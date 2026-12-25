#include "chassis_input.h"
#include "chassis_rl_stance.h"
#include "detect_task.h"
#include "FreeRTOS.h"
#include "task.h"

#define COMMAND_TIMEOUT_MS 100U
#define HEIGHT_HOME_M 0.20f
#define HEIGHT_MAX_FRAME_MS 30U

#define RL_HEIGHT_MIN_M  0.20f
#define RL_HEIGHT_MAX_M  0.37f
#define RL_HEIGHT_SPEED_M_S 1.0f  /* LOCAL and RL spin height command rate */
/* CH0 right is positive. Policy positive yaw turns left. */
#define SPIN_DIRECTION_THRESHOLD 330
static volatile int8_t spin_direction = 1;
int8_t chassis_selected_spin_direction = 1;
#define RL_JUMP_ARM_THRESH  100
#define RL_JUMP_FULL_THRESH 600
#define RL_JUMP_FLICK_MAX_MS 250U
static volatile float rl_height_m = RL_DEFAULT_HEIGHT_M;
static volatile uint32_t rl_jump_count;
static volatile uint8_t rl_jump_armed;
static volatile uint8_t rl_jump_pushing;
static volatile uint32_t rl_jump_push_ms;
static volatile float rl_height_before_push = RL_DEFAULT_HEIGHT_M;
static volatile int16_t right_y;
float chassis_selected_height_m;
float chassis_selected_rl_height_m = RL_DEFAULT_HEIGHT_M;
TwoBoardControlGimbal_t local_dr16_input, gimbal_can_input;
chassis_input_source_t chassis_selected_source;
static volatile uint32_t last_local_ms, last_can_ms, last_aux_ms;
static volatile uint8_t local_valid, can_seen, aux_seen, selector, left_switch;
static volatile uint32_t frames;

void chassis_input_local_received(const RC_ctrl_t *rc)
{
    const uint8_t previous_left = left_switch;
    const uint8_t was_right_up = local_valid && selector == RC_SW_UP;
    local_valid = 0U;
    for (unsigned i = 0; i < 4; ++i) {
        if (rc->rc.ch[i] < -660 || rc->rc.ch[i] > 660) return;
    }
    if (!rc->rc.s[LEFT_SWITCH] || !rc->rc.s[RIGHT_SWITCH]) return;
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - last_local_ms;
    last_local_ms = now;
    selector = rc->rc.s[RIGHT_SWITCH];
    left_switch = rc->rc.s[LEFT_SWITCH];
    right_y = rc->rc.ch[1];
    const uint8_t spin = selector == RC_SW_UP && left_switch == RC_SW_UP;
    const uint8_t local = selector == RC_SW_UP && left_switch == RC_SW_MID;
    const uint8_t entering = !was_right_up || previous_left != left_switch || dt > COMMAND_TIMEOUT_MS;
    if (!spin || entering) spin_direction = 1;
    if (spin) {
        if (rc->rc.ch[0] >= SPIN_DIRECTION_THRESHOLD) spin_direction = -1;
        else if (rc->rc.ch[0] <= -SPIN_DIRECTION_THRESHOLD) spin_direction = 1;
    }
    if (entering || (!local && !spin)) {
        rl_height_m = RL_DEFAULT_HEIGHT_M;
        rl_jump_armed = (right_y <= RL_JUMP_ARM_THRESH);
        rl_jump_pushing = 0U;
    } else if (dt <= HEIGHT_MAX_FRAME_MS) {
        int stick = right_y;
        float prev_h = rl_height_m;
        float h = prev_h + rc_stick_command(stick) * RL_HEIGHT_SPEED_M_S * (0.001f * dt);
        rl_height_m = h < RL_HEIGHT_MIN_M ? RL_HEIGHT_MIN_M : h > RL_HEIGHT_MAX_M ? RL_HEIGHT_MAX_M : h;
        if (spin) {
            /* A fast height change in spin mode must never request a jump. */
            rl_jump_armed = rl_jump_pushing = 0U;
        } else if (stick <= RL_JUMP_ARM_THRESH) {
            rl_jump_armed = 1U;
            rl_jump_pushing = 0U;
        } else if (rl_jump_armed) {
            if (!rl_jump_pushing && stick > RC_DEADBAND) {
                rl_jump_pushing = 1U;
                rl_jump_push_ms = now;
                rl_height_before_push = prev_h;
            }
            if (rl_jump_pushing && stick >= RL_JUMP_FULL_THRESH) {
                if ((uint32_t)(now - rl_jump_push_ms) <= RL_JUMP_FLICK_MAX_MS) {
                    ++rl_jump_count;
                    rl_height_m = rl_height_before_push;
                }
                rl_jump_armed = 0U;
                rl_jump_pushing = 0U;
            }
        }
    }
    ++frames;
    local_valid = 1U;
    detect_hook(DBUS_TOE);
}

void chassis_input_can_received(void)
{
    last_can_ms = HAL_GetTick();
    can_seen = 1U;
    detect_hook(GIMBAL_COMMAND_TOE);
}

/* 0x082 carries self-rescue setpoints. It cannot renew the command timeout. */
void chassis_input_aux_received(void)
{
    last_aux_ms = HAL_GetTick();
    aux_seen = 1U;
}

/* Called in a task critical section: both RX interrupts use priority 5. */
static uint8_t local_online(uint32_t now)
{
    return local_valid && now - last_local_ms <= COMMAND_TIMEOUT_MS && !toe_is_error(DBUS_TOE);
}

static uint8_t can_online(uint32_t now)
{
    return can_seen && now - last_can_ms <= COMMAND_TIMEOUT_MS && !toe_is_error(GIMBAL_COMMAND_TOE);
}

static chassis_input_source_t select_source(uint32_t now)
{
    if (!local_online(now) || !local_dr16_input.mode) return CHASSIS_INPUT_OFF;
    if (selector == RC_SW_UP)
        return left_switch == RC_SW_UP ? CHASSIS_INPUT_RL_SPIN : CHASSIS_INPUT_LOCAL;
    /* Right MID: left UP is BAL200; left MID reserves a zero-force test mode. */
    if (selector == RC_SW_MID)
        return left_switch == RC_SW_UP ? CHASSIS_INPUT_HOLD : CHASSIS_INPUT_OFF;
    if (selector != RC_SW_DOWN || !can_online(now)) return CHASSIS_INPUT_OFF;
    switch (gimbal_can_input.mode) {
    case 6:
        return aux_seen && now - last_aux_ms <= COMMAND_TIMEOUT_MS
            ? CHASSIS_INPUT_CAN : CHASSIS_INPUT_OFF;
    case 1: case 2: case 5: case 7: case 8: case 9: return CHASSIS_INPUT_CAN;
    default: return CHASSIS_INPUT_OFF;
    }
}

void chassis_input_status(chassis_input_status_t *out)
{
    taskENTER_CRITICAL();
    uint32_t now = HAL_GetTick();
    *out = (chassis_input_status_t){
        .ms = now, .frames = frames, .age_ms = now - last_local_ms,
        .left = left_switch, .right = selector, .online = local_online(now),
        .right_y = right_y, .height_m = HEIGHT_HOME_M,
        .can_online = can_online(now), .source = select_source(now)
    };
    taskEXIT_CRITICAL();
}

chassis_input_source_t chassis_input_current(void)
{
    taskENTER_CRITICAL();
    chassis_input_source_t source = select_source(HAL_GetTick());
    taskEXIT_CRITICAL();
    return source;
}

float chassis_input_rl_height_m(void)
{
    taskENTER_CRITICAL();
    float h = rl_height_m;
    taskEXIT_CRITICAL();
    return h;
}

void chassis_input_rl_height_reset(void)
{
    taskENTER_CRITICAL();
    rl_height_m = RL_DEFAULT_HEIGHT_M;
    rl_height_before_push = RL_DEFAULT_HEIGHT_M;
    taskEXIT_CRITICAL();
}

uint32_t chassis_input_rl_jump_count(void)
{
    taskENTER_CRITICAL();
    uint32_t count = rl_jump_count;
    taskEXIT_CRITICAL();
    return count;
}

void chassis_input_select(TwoBoardControlGimbal_t *out)
{
    taskENTER_CRITICAL();
    chassis_selected_source = select_source(HAL_GetTick());
    chassis_selected_height_m = HEIGHT_HOME_M;
    chassis_selected_rl_height_m = (chassis_selected_source == CHASSIS_INPUT_LOCAL ||
                                    chassis_selected_source == CHASSIS_INPUT_RL_SPIN)
                                    ? rl_height_m : RL_DEFAULT_HEIGHT_M;
    chassis_selected_spin_direction = spin_direction;
    switch (chassis_selected_source) {
    case CHASSIS_INPUT_CAN: *out = gimbal_can_input; break;
    case CHASSIS_INPUT_LOCAL:
        *out = local_dr16_input;
        out->chassis_power_limit = gimbal_can_input.chassis_power_limit;
        out->buffer_energy_chassis = gimbal_can_input.buffer_energy_chassis;
        break;
    default: *out = (TwoBoardControlGimbal_t){0}; break;
    }
    taskEXIT_CRITICAL();
}
