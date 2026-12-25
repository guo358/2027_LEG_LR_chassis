"""Compile the firmware input selector with simulated clocks and device status."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory() as work:
    d = Path(work)
    (d / 'FreeRTOS.h').write_text('#define taskENTER_CRITICAL() ((void)0)\n#define taskEXIT_CRITICAL() ((void)0)\n')
    (d / 'detect_task.h').write_text("""
enum { DBUS_TOE, GIMBAL_COMMAND_TOE, CHASSIS_MOTOR1_TOE, CHASSIS_MOTOR2_TOE,
       CHASSIS_MOTOR3_TOE, CHASSIS_MOTOR4_TOE, CHASSIS_MOTOR5_TOE, CHASSIS_MOTOR6_TOE };
void detect_hook(int); int toe_is_error(int);
""")
    (d / 'chassis_task.h').write_text("""
typedef enum { CHASSIS_ZERO_FORCE, CHASSIS_FOLLOW_GIMBAL, CHASSIS_TOP,
               CHASSIS_SELF_SAVING, CHASSIS_VMC_TEXT, CHASSIS_FOOT_HOLD, CHASSIS_HEIGHT_TEST, CHASSIS_RL_CONTROL } chassis_mode_e;
typedef int chassis_state_e, chassis_move_t;
""")
    (d / 'INS_task.h').write_text('typedef int INS_data_t;')
    (d / 'user_lib.h').write_text('#define My_delay_us(x) ((void)0)\n')
    (d / 'task.h').write_text('unsigned xTaskGetTickCount(void);\n')
    (d / 'main.h').write_text('#pragma once\n#include <stdint.h>\nuint32_t HAL_GetTick(void);\n')
    (d / 'bsp_rc.h').write_text('')
    (d / 'test.c').write_text(r'''
#include "chassis_input.h"
#include "wheel_drive.h"
#include "chassis_motor_output.h"
#include "detect_task.h"
#include <assert.h>
static unsigned now, hooks[2];
uint32_t HAL_GetTick(void) { return now; }
void detect_hook(int id) { hooks[id]++; }
int toe_is_error(int id) { return id < 2 && !hooks[id]; }
unsigned xTaskGetTickCount(void) { return now; }
static Joint_Motor_t motor = {.Status = 1};
const Joint_Motor_t *get_joint_right_back_measure_point(void) { return &motor; }
const Joint_Motor_t *get_joint_right_ahead_measure_point(void) { return &motor; }
const Joint_Motor_t *get_joint_left_back_measure_point(void) { return &motor; }
const Joint_Motor_t *get_joint_left_ahead_measure_point(void) { return &motor; }
static float sent[6];
void CAN_cmd_joint1(float x) { sent[0] = x; }
void CAN_cmd_joint2(float x) { sent[1] = x; }
void CAN_cmd_joint3(float x) { sent[2] = x; }
void CAN_cmd_joint4(float x) { sent[3] = x; }
void CAN_cmd_wheel_left(int16_t x) { sent[4] = x; }
void CAN_cmd_wheel_right(int16_t x) { sent[5] = x; }
static chassis_input_source_t packet_source;
uint8_t chassis_control_get_output(chassis_output_snapshot_t *out) {
    *out = (chassis_output_snapshot_t){
        .sequence=1, .tick=now, .source=packet_source, .owner=CHASSIS_OWNER_BALANCE,
        .mode=packet_source==CHASSIS_INPUT_RL_SPIN ? CHASSIS_RL_CONTROL :
              packet_source==CHASSIS_INPUT_HOLD ? CHASSIS_FOOT_HOLD : CHASSIS_FOLLOW_GIMBAL,
        .wheel_left=5, .wheel_right=6, .joint={1,2,3,4}
    };
    return 1;
}
static void check_send(chassis_input_source_t packet, unsigned active) {
    packet_source = packet;
    for (unsigned i=0; i<6; ++i) sent[i] = -1;
    chassis_motor_output_send();
    int signs[6] = {1,1,1,1,LR_WHEEL_LEFT_POLARITY,LR_WHEEL_RIGHT_POLARITY};
    for (int i=0; i<6; ++i) assert(sent[i] == (i<active ? signs[i]*(i+1) : 0));
}
int main(void) {
    RC_ctrl_t rc = {0};
    TwoBoardControlGimbal_t selected;
    rc.rc.s[LEFT_SWITCH] = RC_SW_UP;
    rc.rc.s[RIGHT_SWITCH] = RC_SW_DOWN;
    gimbal_can_input.mode = 8;
    chassis_input_can_received();
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    local_dr16_input.mode = 2;
    chassis_input_local_received(&rc);
    chassis_input_select(&selected);
    assert(chassis_selected_source == CHASSIS_INPUT_CAN && selected.mode == 8);
    check_send(CHASSIS_INPUT_CAN, 6);
    now = 101;
    chassis_input_can_received();
    assert(chassis_input_current() == CHASSIS_INPUT_OFF && hooks[DBUS_TOE] == 1);
    check_send(CHASSIS_INPUT_CAN, 0);
    rc.rc.s[RIGHT_SWITCH] = RC_SW_MID;
    chassis_input_local_received(&rc);
    assert(chassis_input_current() == CHASSIS_INPUT_HOLD);
    check_send(CHASSIS_INPUT_CAN, 0);
    check_send(CHASSIS_INPUT_HOLD, 6);
    rc.rc.s[LEFT_SWITCH] = RC_SW_MID;
    local_dr16_input.mode = 1;
    rc.rc.ch[1] = 660;
    chassis_input_local_received(&rc);
    chassis_input_select(&selected);
    assert(chassis_selected_height_m == 0.20f && selected.mode == 0 && selected.vx_set == 0);
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    check_send(CHASSIS_INPUT_HOLD, 0);
    rc.rc.s[LEFT_SWITCH] = RC_SW_UP;
    local_dr16_input.mode = 2;
    rc.rc.ch[1] = 0;
    now += 101;
    check_send(CHASSIS_INPUT_HOLD, 0);
    rc.rc.s[RIGHT_SWITCH] = RC_SW_UP;
    chassis_input_local_received(&rc);
    chassis_input_select(&selected);
    assert(chassis_selected_source == CHASSIS_INPUT_RL_SPIN && selected.mode == 0);
    assert(chassis_selected_rl_height_m == 0.300f);
    check_send(CHASSIS_INPUT_LOCAL, 0);
    check_send(CHASSIS_INPUT_RL_SPIN, 6);
    unsigned jump_count=chassis_input_rl_jump_count();
    assert(chassis_selected_spin_direction==1);
    rc.rc.ch[0]=330;
    rc.rc.ch[1]=660;
    now+=20; chassis_input_local_received(&rc); chassis_input_select(&selected);
    assert(chassis_selected_spin_direction==-1);
    float raised=chassis_selected_rl_height_m;
    assert(raised>.3199f && raised<.3201f);
    rc.rc.ch[0]=-329;
    rc.rc.ch[1]=0;
    now+=20; chassis_input_local_received(&rc); chassis_input_select(&selected);
    assert(chassis_selected_spin_direction==-1 && chassis_selected_rl_height_m==raised);
    for (int x=-30; x<=30; ++x) {
        rc.rc.ch[1]=x;
        now+=14; chassis_input_local_received(&rc); chassis_input_select(&selected);
        assert(chassis_selected_rl_height_m == raised);
    }
    rc.rc.ch[1]=-660;
    now+=20; chassis_input_local_received(&rc); chassis_input_select(&selected);
    assert(chassis_selected_rl_height_m>.2999f && chassis_selected_rl_height_m<.3001f);
    rc.rc.ch[1]=0;
    rc.rc.ch[0]=-330;
    now+=20; chassis_input_local_received(&rc); chassis_input_select(&selected);
    assert(chassis_selected_spin_direction==1);
    rc.rc.ch[0]=0;
    for (int dir=1; dir>=-1; dir-=2) {
        rc.rc.ch[1] = 660*dir;
        for (int i=0; i<200; ++i) { now+=14; chassis_input_local_received(&rc); }
        chassis_input_select(&selected);
        assert(chassis_selected_rl_height_m == (dir==1 ? 0.37f : 0.20f));
        assert(chassis_input_rl_jump_count()==jump_count);
    }
    now+=101;
    check_send(CHASSIS_INPUT_RL_SPIN, 0);
    rc.rc.ch[1] = 0;
    chassis_input_local_received(&rc);
    chassis_input_select(&selected);
    assert(chassis_selected_source == CHASSIS_INPUT_RL_SPIN);
    assert(chassis_selected_rl_height_m==.300f && chassis_selected_spin_direction==1);
    rc.rc.s[LEFT_SWITCH] = RC_SW_MID;
    local_dr16_input.mode = 1;
    chassis_input_local_received(&rc);
    chassis_input_select(&selected);
    assert(chassis_selected_source == CHASSIS_INPUT_LOCAL && selected.mode == 1);
    assert(chassis_selected_rl_height_m == 0.300f);
    check_send(CHASSIS_INPUT_RL_SPIN, 0);
    check_send(CHASSIS_INPUT_HOLD, 0);
    check_send(CHASSIS_INPUT_LOCAL, 6);
    for (int x=-30; x<=30; ++x) {
        rc.rc.ch[1]=x;
        now+=14; chassis_input_local_received(&rc); chassis_input_select(&selected);
        assert(chassis_selected_rl_height_m == .300f);
    }
    rc.rc.ch[1]=-660;
    now+=20; chassis_input_local_received(&rc); chassis_input_select(&selected);
    assert(chassis_selected_rl_height_m>.2799f && chassis_selected_rl_height_m<.2801f);
    chassis_input_rl_height_reset();
    chassis_input_select(&selected);
    assert(chassis_input_rl_height_m()==0.300f && chassis_selected_rl_height_m==0.300f);
    rc.rc.ch[1]=0;
    now += 101;
    check_send(CHASSIS_INPUT_LOCAL, 0);
    chassis_input_local_received(&rc);
    assert(chassis_input_current() == CHASSIS_INPUT_LOCAL);
    rc.rc.s[RIGHT_SWITCH] = RC_SW_DOWN;
    chassis_input_local_received(&rc);
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    chassis_input_can_received();
    gimbal_can_input.mode = 6;
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    chassis_input_aux_received();
    assert(chassis_input_current() == CHASSIS_INPUT_CAN);
    now += 101;
    chassis_input_local_received(&rc);
    chassis_input_can_received();
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    gimbal_can_input.mode = 8;
    now += 101;
    chassis_input_local_received(&rc);
    chassis_input_aux_received();
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    chassis_input_can_received();
    rc.rc.s[LEFT_SWITCH] = RC_SW_DOWN;
    local_dr16_input.mode = 0;
    chassis_input_local_received(&rc);
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    for (unsigned i = 1; i <= 3; ++i) {
        rc.rc.s[RIGHT_SWITCH] = i;
        chassis_input_local_received(&rc);
        assert(chassis_input_current() == CHASSIS_INPUT_OFF);
    }
    rc.rc.s[LEFT_SWITCH] = RC_SW_UP;
    local_dr16_input.mode = 2;
    rc.rc.ch[3] = 800;
    chassis_input_local_received(&rc);
    assert(chassis_input_current() == CHASSIS_INPUT_OFF);
}
''')
    source = root / 'application/chassis_control'
    exe = d / 'test.exe'
    for left, right in [(1,1),(-1,1),(1,-1),(-1,-1)]:
        subprocess.run(['gcc', '-std=c11', '-I'+str(d), '-I'+str(source), '-I'+str(root/'application'),
                        f'-DLR_WHEEL_LEFT_POLARITY={left}', f'-DLR_WHEEL_RIGHT_POLARITY={right}',
                        str(d/'test.c'), str(source/'chassis_input.c'), str(source/'chassis_motor_output.c'),
                        str(source/'chassis_output_gate.c'), '-o', str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
    print('PASS: RL spin source, height hold, direction latch and jump suppression, independent DR16/CAN authority, timeouts, down, invalid frame, six CAN outputs and four wheel polarities')
