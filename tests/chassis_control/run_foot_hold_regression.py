"""Exercise the real foot hold, both leg models and the CAN torque mapping."""
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[2]
hold = root / "user/Small_Stool_test"
models = root / "algorithm"
with tempfile.TemporaryDirectory() as work:
    d = Path(work)
    (d / "FreeRTOS.h").write_text("")
    (d / "task.h").write_text("""
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
unsigned xTaskGetTickCount(void);
""")
    (d / "main.h").write_text("#include <stdint.h>\n#include <stddef.h>\n")
    (d / "chassis_motor_output.h").write_text("""
#include "chassis_task.h"
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10U
enum { CHASSIS_INPUT_HOLD = 2, CHASSIS_OWNER_POSITION = 2, CHASSIS_OWNER_BALANCE = 3, CHASSIS_INPUT_HEIGHT = 4 };
typedef struct { float angle_pitch, angle_roll, wx, wy; } INS_data_t;
uint8_t INS_balance_read(INS_data_t *);
uint8_t chassis_motors_ready(void);
typedef struct {
    unsigned tick, mode, left_model_valid, right_model_valid;
    float q[4], dq[6], height_command;
} chassis_state_snapshot_t;
int chassis_control_get_state(chassis_state_snapshot_t *);
int chassis_input_current(void);
void chassis_control_set_owner(int);
""")
    (d / "check.c").write_text(r"""
#include "small_stool.h"
#include "chassis_motor_output.h"
#include "rm26_leg_parameters.h"
#include <assert.h>
#include <math.h>
#include "wheel_drive.h"
static INS_data_t imu;
static int ready, motors = 1;
uint8_t chassis_motors_ready(void) { return motors; }
float loop_fp32_constrain(float x, float a, float b) { return x; } /* unused gimbal PID */
uint8_t INS_balance_read(INS_data_t *s) { *s = imu; return ready; }
static chassis_state_snapshot_t state;
static int source = CHASSIS_INPUT_HOLD, owner;
static unsigned now = 10;
unsigned xTaskGetTickCount(void) { return now; }
int chassis_input_current(void) { return source; }
void chassis_control_set_owner(int value) { owner = value; }
int chassis_control_get_state(chassis_state_snapshot_t *s) { *s = state; return 1; }
static void target(const rm26_leg_side_parameters_t *side, float y, float *a, float *b) {
    rm26_leg_model_t model;
    rm26_leg_pose_t pose;
    float dl, dt;
    assert(rm26_leg_model_init(&model, &side->linkage, &side->input[0], &side->input[1]) == RM26_LEG_OK);
    assert(rm26_leg_inverse(&model, fabsf(y), atan2f(y, 0), 0, 0, a, b) == RM26_LEG_OK);
    assert(rm26_leg_solve(&model, *a, *b, 0, 0, &pose, &dl, &dt) == RM26_LEG_OK);
    assert(fabsf(pose.wheel_x) < 1e-5f && fabsf(pose.wheel_y - y) < 1e-5f);
}
static void expect(int active, float lf, float lb, float rf, float rb) {
    chassis_move_t m = {.chassis_mode=state.mode};
    owner = 0;
    small_stool_apply(&m);
    assert(owner == (active ? CHASSIS_OWNER_POSITION : 0));
    assert(fabsf(m.Joint_Left_Ahead.set_Tp - lf) < 1e-5f);
    assert(fabsf(m.Joint_Left_Back.set_Tp - lb) < 1e-5f);
    assert(fabsf(m.Joint_Right_Ahead.set_Tp - rf) < 1e-5f);
    assert(fabsf(m.Joint_Right_Back.set_Tp - rb) < 1e-5f);
}
static void place(Leg_state_t *leg, const rm26_leg_side_parameters_t *side, float y) {
    float a,b,dl,dt;
    target(side, y, &a, &b);
    assert(rm26_leg_model_init(&leg->model, &side->linkage, &side->input[0], &side->input[1]) == RM26_LEG_OK);
    assert(rm26_leg_solve(&leg->model, a,b,0,0,&leg->model_pose,&dl,&dt)==RM26_LEG_OK);
    leg->leg_L = leg->model_pose.length;
    leg->leg_phi0 = leg->model_pose.theta;
    leg->leg_L_set = .2f;
    leg->model_valid = 1;
}
int main(void) {
    state.mode = CHASSIS_FOOT_HOLD;
    state.height_command = 0.20f;
    state.left_model_valid = state.right_model_valid = 1;
    state.tick = now;
    target(&g_rm26_leg_robot_parameters.left, -0.20f, &state.q[1], &state.q[0]);
    target(&g_rm26_leg_robot_parameters.right, -0.20f, &state.q[2], &state.q[3]);
    small_stool_update();
    expect(1, 0, 0, 0, 0);
    for (int i=0; i<4; i++) state.q[i] += 0.01f * (i+1);
    small_stool_update();
    expect(1, -0.035f, -0.070f, 0.105f, 0.140f);
    state.dq[0] = state.dq[3] = 40;
    small_stool_update();
    expect(1, -1.2f, -0.070f, 0.105f, 1.2f);
    now += 11;
    expect(1, -1.2f, -0.070f, 0.105f, 1.2f);
    state.tick = now;
    state.left_model_valid = 0;
    small_stool_update();
    expect(1, 0, 0, 0.105f, 1.2f);
    state.left_model_valid = 1;
    state.right_model_valid = 0;
    small_stool_update();
    expect(1, -1.2f, -0.070f, 0, 0);
    state.right_model_valid = 1;
    state.dq[1] = NAN;
    small_stool_update();
    expect(1, 0, 0, 0.105f, 1.2f);
    state.dq[1] = 0;
    state.mode = CHASSIS_HEIGHT_TEST;
    source = CHASSIS_INPUT_HEIGHT;
    state.dq[0] = state.dq[3] = 0;
    for (int mm = 150; mm <= 250; ++mm) {
        state.height_command = mm * 0.001f;
        target(&g_rm26_leg_robot_parameters.left, -state.height_command, &state.q[1], &state.q[0]);
        target(&g_rm26_leg_robot_parameters.right, -state.height_command, &state.q[2], &state.q[3]);
        small_stool_update();
        expect(1, 0, 0, 0, 0);
    }
    state.mode = CHASSIS_FOOT_HOLD;
    expect(0, 0, 0, 0, 0);
    state.height_command = 0.20f;
    state.tick = now;
    source = CHASSIS_INPUT_HOLD;
    motor_measure_t l = {0}, r = {0};
    chassis_move_t m = {.chassis_mode=state.mode, .L_set=.20f};
    m.Wheel_Left.chassis_motor_measure = &l;
    m.Wheel_Right.chassis_motor_measure = &r;
    place(&m.Left_Leg, &g_rm26_leg_robot_parameters.left, -.20f);
    place(&m.Right_Leg, &g_rm26_leg_robot_parameters.right, -.20f);
    #define STEP() do { owner=0; m.Wheel_Left.set_current=m.Wheel_Right.set_current=0; small_stool_balance(&m); } while(0)
    small_stool_reset();
    small_stool_update();
    STEP(); assert(!owner); /* no IMU */
    ready = 1;
    m.Left_Leg.model_pose.wheel_x = .04f;
    STEP(); assert(owner==CHASSIS_OWNER_POSITION && !m.Wheel_Left.set_current);
    m.Left_Leg.model_pose.wheel_x = 0;
    STEP(); assert(owner==CHASSIS_OWNER_POSITION && !m.Wheel_Left.set_current);
    assert(m.Joint_Left_Ahead.set_Tp == 0 && m.Joint_Right_Back.set_Tp == 0);
    assert(fabsf(STOOL_GROUND_N - 51.012f) < .001f);
    assert(fabsf(STOOL_SUPPORT_N - 38.50425f) < .001f);
    for (int ms=1;ms<=1200;ms++) {
        imu.angle_pitch = .01f;
        now++;
        STEP();
        if (ms <= 1000) assert(!m.Wheel_Left.set_current);
        if (ms==1001) assert(m.Wheel_Left.set_current > 0 && m.Wheel_Left.set_current < 60);
        assert(owner == (ms<1000 ? CHASSIS_OWNER_POSITION : CHASSIS_OWNER_BALANCE));
        float expected = fminf(1, ms/1000.f)*4.81303f;
        assert(fabsf(m.Joint_Left_Ahead.set_Tp-expected)<.02f);
        assert(fabsf(m.Joint_Left_Back.set_Tp+expected)<.02f);
        assert(fabsf(m.Joint_Right_Ahead.set_Tp+expected)<.02f);
        assert(fabsf(m.Joint_Right_Back.set_Tp-expected)<.02f);
    }
    imu.angle_pitch = 0.03f;
    STEP(); int i = m.Wheel_Left.set_current;
    assert(i > 0 && m.Wheel_Right.set_current == -i);
    imu.angle_pitch = -0.03f;
    STEP(); assert(m.Wheel_Left.set_current == -i && m.Wheel_Right.set_current == i);
    imu.angle_pitch = .25f;
    STEP(); assert(m.Wheel_Left.set_current == (int)(3.3f*LR_WHEEL_CURRENT_PER_NM));
    imu.angle_pitch = 0;
    m.Left_Leg.model_pose.wheel_x = .08f;
    STEP(); assert(small_stool_phase() == STOOL_BALANCE && owner == CHASSIS_OWNER_BALANCE);
    m.Left_Leg.model_pose.wheel_x = 0;
    m.Leg_State.kf_dx = .1;
    STEP(); assert(m.Wheel_Left.set_current < 0 && m.Wheel_Right.set_current > 0);
    m.Leg_State.kf_dx = 0;
    imu.wy = .2f;
    STEP(); assert(m.Wheel_Left.set_current > 0);
    imu.wy = -.2f;
    STEP(); assert(m.Wheel_Left.set_current < 0 && m.Wheel_Right.set_current > 0);
    imu.wy = 0;
    /* LR roll positive means left down: left support must increase. */
    imu.angle_roll = .05f;
    STEP(); assert(fabsf(m.Joint_Left_Ahead.set_Tp) > fabsf(m.Joint_Right_Ahead.set_Tp));
    imu.angle_roll = -.05f;
    STEP(); assert(fabsf(m.Joint_Left_Ahead.set_Tp) < fabsf(m.Joint_Right_Ahead.set_Tp));
    imu.angle_roll = 0;
    l.speed_rads = 30;
    STEP(); assert(owner == CHASSIS_OWNER_BALANCE);
    l.speed_rads = 0;
    STEP(); assert(owner == CHASSIS_OWNER_BALANCE);
    small_stool_reset(); small_stool_update();
    STEP(); assert(small_stool_phase()==STOOL_LOADING);
    imu.angle_roll = .50f;
    STEP(); assert(owner == CHASSIS_OWNER_POSITION);
    imu.angle_roll = 0;
    small_stool_reset(); small_stool_update();
    STEP(); assert(small_stool_phase()==STOOL_LOADING);
    ready = 0;
    STEP(); assert(!owner && !m.Wheel_Right.set_current);
    ready = 1;
    small_stool_reset(); small_stool_update();
    STEP(); assert(small_stool_phase()==STOOL_LOADING);
    now += 11;
    STEP(); assert(small_stool_phase()==STOOL_LOADING && owner == CHASSIS_OWNER_POSITION);
    small_stool_reset(); STEP();
    motors = 0;
    STEP(); assert(!owner && !m.Wheel_Right.set_current);
    source = 0;
    small_stool_update();
    expect(0, 0, 0, 0, 0);
}
""")
    exe = d / "check.exe"
    subprocess.run(["gcc", "-std=c11", "-I", d, "-I", hold, "-I", models,
                    "-I", root / "application/chassis_control", "-I", root / "Task",
                    "-I", root / "application", models / "LQR_K.c", models / "PID.c",
                    d / "check.c", hold / "small_stool.c", models / "rm26_leg_model.c",
                    models / "rm26_leg_parameters.c", "-lm", "-o", exe], check=True)
    subprocess.run([exe], check=True)
    print("PASS: support ramp, LQR, independent leg failure, hold snapshot age, disabled trip and retained motor/IMU checks")
