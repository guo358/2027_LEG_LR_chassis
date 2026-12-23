#include "chassis_input.h"
#include "detect_task.h"
#include "FreeRTOS.h"
#include "task.h"

#define COMMAND_TIMEOUT_MS 100U
#define HEIGHT_HOME_M 0.20f
#define HEIGHT_MIN_M  0.15f
#define HEIGHT_MAX_M  0.25f
#define HEIGHT_SPEED_M_S 0.05f
#define HEIGHT_DEADBAND 30
#define HEIGHT_MAX_FRAME_MS 30U
static volatile float height_m = HEIGHT_HOME_M;
static volatile int16_t right_y;
float chassis_selected_height_m;
TwoBoardControlGimbal_t local_dr16_input, gimbal_can_input;
chassis_input_source_t chassis_selected_source;
static volatile uint32_t last_local_ms, last_can_ms, last_aux_ms;
static volatile uint8_t local_valid, can_seen, aux_seen, selector, left_switch;
static volatile uint32_t frames;

void chassis_input_local_received(const RC_ctrl_t *rc)
{
    uint8_t was_height = local_valid && left_switch == RC_SW_UP && selector == RC_SW_UP;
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
    /* Integrate only on new DR16 frames, never extrapolate during signal loss.
     * Re-enter at 20 cm. Ignore missed intervals instead of catching up. */
    if (!was_height || left_switch != RC_SW_UP || selector != RC_SW_UP ||
        dt > COMMAND_TIMEOUT_MS) {
        height_m = HEIGHT_HOME_M;
    } else if (dt <= HEIGHT_MAX_FRAME_MS) {
        int stick = right_y;
        int value = stick > HEIGHT_DEADBAND ? stick - HEIGHT_DEADBAND :
                    stick < -HEIGHT_DEADBAND ? stick + HEIGHT_DEADBAND : 0;
        float h = height_m + value * (HEIGHT_SPEED_M_S / (660 - HEIGHT_DEADBAND)) * (0.001f * dt);
        height_m = h < HEIGHT_MIN_M ? HEIGHT_MIN_M : h > HEIGHT_MAX_M ? HEIGHT_MAX_M : h;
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
        return left_switch == RC_SW_UP ? CHASSIS_INPUT_HEIGHT : CHASSIS_INPUT_LOCAL;
    if (selector == RC_SW_MID) return CHASSIS_INPUT_HOLD;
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
        .right_y = right_y, .height_m = height_m,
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

void chassis_input_select(TwoBoardControlGimbal_t *out)
{
    taskENTER_CRITICAL();
    chassis_selected_source = select_source(HAL_GetTick());
    chassis_selected_height_m = chassis_selected_source == CHASSIS_INPUT_HEIGHT ? height_m : HEIGHT_HOME_M;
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
