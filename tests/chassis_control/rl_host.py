"""Host stubs for the firmware controller."""
from pathlib import Path

root = Path(__file__).resolve().parents[2]
ctrl = root / "application/chassis_control"
model = root / "algorithm"
def prepare(d, *, mock_action=True):
    (d/"chassis_rl_controller.c").write_bytes((ctrl/"chassis_rl_controller.c").read_bytes())
    (d/"chassis_task.h").write_text("""
typedef struct { float Position, Speed, speed_rads; } Measure;
typedef struct { Measure *chassis_motor_measure; float set_Tp,Tp; int set_current; } Motor;
typedef struct { Motor Joint_Left_Ahead,Joint_Left_Back,Joint_Right_Back,Joint_Right_Ahead,
                       Wheel_Left,Wheel_Right;
                 struct { float leg_L; int model_valid; } Left_Leg,Right_Leg;
                 float vx_set, wz_set; } chassis_move_t;
#define Maxout_3508 3.3f
enum { CHASSIS_INPUT_LOCAL, CHASSIS_INPUT_RL_SPIN };
static int chassis_selected_source = CHASSIS_INPUT_LOCAL;
#define WheelRadius .065f
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10U
""")
    for name in ["chassis_motor_output.h","chassis_control.h","INS_task.h","FreeRTOS.h","task.h"]:
        (d/name).touch()
    headers = r"""
#include <assert.h>
#include "rm26_leg_parameters.h"
#include "chassis_rl_shadow.h"
float INS_projected_gravity[3]={0,0,-1};
static unsigned tick;
#define xTaskGetTickCount() tick
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
static int online=1, imu_ok_mock=1;
#define chassis_motors_ready() online
#define chassis_control_set_owner(x) ((void)0)
typedef struct {float angle_pitch,angle_roll,wx,wy,wz;} INS_data_t;
static INS_data_t sample;
static int INS_balance_read(INS_data_t *imu) { *imu=sample; return imu_ok_mock; }
"""
    if not mock_action:
        return headers
    return headers + r"""
static unsigned age;
void chassis_rl_shadow_reset_history(void) {}
uint8_t chassis_rl_shadow_get_action(chassis_rl_action_t *a) {
    *a=(chassis_rl_action_t){.init_ok=1,.reference_ok=1,.tick=tick,.obs_tick=tick-age};
    return 1;
}
#include "chassis_rl_controller.c"
"""
