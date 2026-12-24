"""Check the RL recovery reference, geometric extension and policy handoff."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
ctrl = root / "application/chassis_control"
model = root / "algorithm"
with tempfile.TemporaryDirectory() as tmp:
    d = Path(tmp)
    (d/"chassis_rl_controller.c").write_bytes((ctrl/"chassis_rl_controller.c").read_bytes())
    (d/"chassis_task.h").write_text("""
typedef struct { float Position, Speed, speed_rads; } Measure;
typedef struct { Measure *chassis_motor_measure; float set_Tp,Tp; int set_current; } Motor;
typedef struct { Motor Joint_Left_Ahead,Joint_Left_Back,Joint_Right_Back,Joint_Right_Ahead,
                       Wheel_Left,Wheel_Right;
                 struct { float leg_L; int model_valid; } Left_Leg,Right_Leg; } chassis_move_t;
#define WheelRadius .065f
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10U
""")
    for name in ["chassis_motor_output.h","chassis_control.h","INS_task.h","FreeRTOS.h","task.h"]:
        (d/name).touch()
    (d/"check.c").write_text(r"""
#include <assert.h>
#include "rm26_leg_parameters.h"
#include "chassis_rl_shadow.h"
static unsigned tick;
#define xTaskGetTickCount() tick
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
#define chassis_motors_ready() 1
#define chassis_control_set_owner(x) ((void)0)
typedef struct {float angle_pitch,angle_roll,wx,wy,wz;} INS_data_t;
static INS_data_t sample;
static int INS_balance_read(INS_data_t *imu) { *imu=sample; return 1; }
void chassis_rl_shadow_reset_history(void) {}
uint8_t chassis_rl_shadow_get_action(chassis_rl_action_t *a) {
    *a=(chassis_rl_action_t){.init_ok=1,.reference_ok=1,.tick=tick};
    return 1;
}
#include "chassis_rl_controller.c"
int main(void) {
    Measure m[6]={0};
    chassis_move_t c={{m},{m+1},{m+2},{m+3},{m+4},{m+5}};
    chassis_rl_controller_reset();
    float prev[4]={-.98f,-.98f,-.98f,-.98f};
    for(tick=0;tick<1200;tick++) {
        for(int i=0;i<4;i++)
            m[i].Position=(prev[i]-g_rl_joint_offset[i])*g_rl_joint_sign[i];
        chassis_rl_controller_step(&c);
        if(chassis_rl_controller_phase()==RL_PHASE_ACTIVE) break;
        assert(chassis_rl_controller_phase()==RL_PHASE_RECOVER);
        assert(!c.Wheel_Left.set_current && !c.Wheel_Right.set_current);
        for(int i=0;i<4;i++){
            float ref=g_chassis_rl_ctrl.q_target[i];
            assert(fabsf(ref-prev[i])<=0.001501f);
            prev[i]=ref;
        }
    }
    assert(tick>=600 && tick<1200);
    for(int i=0;i<4;i++)
        assert(fabsf(g_chassis_rl_ctrl.q_target[i]+.32033f)<1e-5f);
    for(int i=0;i<2;i++){
        const rm26_leg_side_parameters_t *s=i?&g_rm26_leg_robot_parameters.right:
                                              &g_rm26_leg_robot_parameters.left;
        rm26_leg_model_t model;
        rm26_leg_pose_t p;
        float dl,dt;
        assert(rm26_leg_model_init(&model,&s->linkage,&s->input[0],&s->input[1])==RM26_LEG_OK);
        assert(rm26_leg_solve(&model,m[2*i+1].Position,m[2*i].Position,0,0,&p,&dl,&dt)==RM26_LEG_OK);
        assert(fabsf(p.length+.065f-RL_DEFAULT_HEIGHT_M)<.002f);
    }
    c.Left_Leg.model_valid=c.Right_Leg.model_valid=1;
    assert(g_chassis_rl_ctrl.ramp_scale==0.0f);
    c.Right_Leg.leg_L=.235f;
    sample=(INS_data_t){.angle_pitch=.25f,.angle_roll=-.26f,.wx=1.4f,.wy=-2.67f,.wz=-9.1f};
    c.Left_Leg.leg_L=.16f;
    m[4].speed_rads=-25;
    assert(chassis_rl_spin_command(&c,1)==8.0f);
    for(unsigned t=0;t<600;t++){ ++tick; assert(chassis_rl_spin_command(&c,1)==8.0f); }
    assert(chassis_rl_spin_command(&c,-1)==0.0f);
    sample.wz=-1.1f;
    assert(chassis_rl_spin_command(&c,-1)==0.0f);
    sample.wz=-.9f;
    assert(chassis_rl_spin_command(&c,-1)==-8.0f);
    sample.wz=8.0f;
    assert(chassis_rl_spin_command(&c,-1)==-8.0f);
    assert(chassis_rl_spin_command(&c,1)==0.0f);
    sample.wz=0;
    assert(chassis_rl_spin_command(&c,1)==8.0f);
    sample.wy=NAN;
    assert(chassis_rl_spin_command(&c,1)==0);
    sample=(INS_data_t){0};
    c.Left_Leg.leg_L=.235f;
    m[4].speed_rads=m[5].speed_rads=0;
    assert(chassis_rl_spin_command(&c,1)==8.0f);
    c.Left_Leg.model_valid=0;
    assert(chassis_rl_spin_command(&c,1)==0);
    c.Left_Leg.model_valid=1;
    chassis_rl_controller_reset();
    assert(chassis_rl_spin_command(&c,1)==0);
}
""")
    exe = d/"check.exe"
    subprocess.run(["gcc","-std=c11","-I",d,"-I",ctrl,"-I",model,d/"check.c",
                    model/"rm26_leg_model.c",model/"rm26_leg_parameters.c","-lm","-o",exe],check=True)
    subprocess.run([exe],check=True)
    print("PASS: RL recovery slew, zero wheels, 235 mm legs, policy zero, immediate 8 rad/s command during torque ramp, continuous spin, reversal, invalid feedback and reset")
