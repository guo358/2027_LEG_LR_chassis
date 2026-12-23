"""Host tests using the firmware EKF, CMSIS matrix kernels and velocity filter."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
matrix = root / 'Drivers/CMSIS/DSP/Source/MatrixFunctions'
chassis = (root/'Task/chassis_task.c').read_text(encoding='utf-8')
def block(start, stop):
    a = chassis.index(start)
    return chassis[a:chassis.index(stop, a)]
speed = block('static void chassis_speed_calc(void)\n{', 'static void chassis_Fn_calc(void)\n{')
params = block('KalmanFilter_t BodyMotionEstimation;', 'float Leg_L;')
init = block('Kalman_Filter_Init(&BodyMotionEstimation', 'chassis_move.Wheel_Left.chassis_motor_measure=')
update = block('chassis_speed_calc();', 'if(fabs(chassis_move.Leg_State.kf_dx)')
headers = {
'main.h': r"""
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { uint16_t CCR4; } Timer;
typedef struct { Timer *Instance; } TIM_HandleTypeDef;
#define HAL_TIM_PWM_Start(...) ((void)0)
""",
'arm_math.h': r"""
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
typedef float float32_t;
typedef enum {ARM_MATH_SUCCESS,ARM_MATH_SIZE_MISMATCH,ARM_MATH_SINGULAR} arm_status;
typedef struct { uint16_t numRows,numCols; float *pData; } arm_matrix_instance_f32;
typedef arm_matrix_instance_f32 M;
void arm_mat_init_f32(M*, uint16_t, uint16_t, float*);
arm_status arm_mat_mult_f32(const M*,const M*,M*);
arm_status arm_mat_add_f32(const M*,const M*,M*);
arm_status arm_mat_sub_f32(const M*,const M*,M*);
arm_status arm_mat_trans_f32(const M*,M*);
arm_status arm_mat_inverse_f32(const M*,M*);
#define arm_cos_f32 cosf
#define arm_sin_f32 sinf
""",
'FreeRTOS.h': '',
'chassis_motor_output.h': r"""
#pragma once
#include "chassis_task.h"
#include "INS_task.h"
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10U
enum { CHASSIS_INPUT_HOLD=2, CHASSIS_INPUT_HEIGHT=4, CHASSIS_OWNER_POSITION=2, CHASSIS_OWNER_BALANCE=3 };
typedef struct { unsigned tick, mode, left_model_valid, right_model_valid;
    float q[4], dq[6], height_command; } chassis_state_snapshot_t;
static int chassis_motors_ready(void) { return 1; }
static int chassis_input_current(void) { return CHASSIS_INPUT_HOLD; }
static int chassis_control_get_state(chassis_state_snapshot_t *s) { return 0; }
static void chassis_control_set_owner(int value) { (void)value; }
""",
'task.h': r"""
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
extern unsigned tick;
#define xTaskGetTickCount() (tick)
#define vTaskDelay(ms) ((void)0)
""",
'BMI088driver.h': r"""
typedef struct { float gyro[3], accel[3], temp; } bmi088_real_data_t;
#define BMI088_init() 0
#define BMI088_read(...) 0
""",
}
test = r"""
#include <assert.h>
#include <stdio.h>
#include "INS_task.c"
#include "chassis_task.h"
#include "small_stool.h"
#include "rm26_leg_parameters.h"
unsigned tick;
TIM_HandleTypeDef htim3;
float loop_fp32_constrain(float x,float a,float b) {return x;}
chassis_move_t chassis_move;
PARAMS
SPEED
static void fuse(void) { UPDATE }
static void check(float x, float y, float tol, int line) {
    if (!(fabsf(x-y) < tol)) {
        fprintf(stderr,"line %d got %.7f expected %.7f +/- %.7f\n",line,x,y,tol);
        exit(1);
    }
}
#define NEAR(x,y,tol) check(x,y,tol,__LINE__)
static void sample(float gx,float gy,float gz,float ax,float ay,float az) {
    float g[]={gx,gy,gz}, a[]={ax,ay,az};
    ++tick;
    ins_process_sample(g,a,1);
}
static void set_leg(Leg_state_t *leg, const rm26_leg_side_parameters_t *s, float angle) {
    float a,b,dl,dt;
    assert(rm26_leg_model_init(&leg->model,&s->linkage,&s->input[0],&s->input[1])==RM26_LEG_OK);
    assert(rm26_leg_inverse(&leg->model,.2f,angle,0,0,&a,&b)==RM26_LEG_OK);
    assert(rm26_leg_solve(&leg->model,a,b,0,0,&leg->model_pose,&dl,&dt)==RM26_LEG_OK);
    leg->model_valid=1;
    leg->leg_L=leg->model_pose.length;
    leg->leg_L_set=.2f;
    leg->leg_phi0=leg->model_pose.theta;
}
static void control_step(void) {
    chassis_move.Wheel_Left.set_current=chassis_move.Wheel_Right.set_current=0;
    fuse();
    small_stool_balance(&chassis_move);
}
int main(int argc, char **argv) {
    INS_Init();
    for(int i=0;i<1000;i++) sample(0,0,0,0,0,-9.81f);
    assert(ins_sample_valid);
    NEAR(INS_data.ax,0,1e-5f); NEAR(INS_data.ay,0,1e-5f); NEAR(INS_data.az,0,1e-5f);
    NEAR(INS_projected_gravity[2],-1,1e-6f);
    INIT
    motor_measure_t left={0}, right={0};
    chassis_move.Wheel_Left.chassis_motor_measure=&left;
    chassis_move.Wheel_Right.chassis_motor_measure=&right;
    chassis_move.chassis_mode=CHASSIS_FOOT_HOLD;
    chassis_move.L_set=.2f;
    set_leg(&chassis_move.Left_Leg,&g_rm26_leg_robot_parameters.left,-1.570796327f);
    set_leg(&chassis_move.Right_Leg,&g_rm26_leg_robot_parameters.right,1.570796327f);
    small_stool_reset();
    for (int i=0;i<1250;i++) {
        sample(0,0,0,0,0,-9.81f);
        control_step();
    }
    assert(small_stool_phase()==STOOL_BALANCE);
    int axis=atoi(argv[1]), dir=atoi(argv[2]);
    int count=axis==2?1571:200;
    for(int i=1;i<=count;i++) {
        /* Positive physical FLU rotation: left up, nose down, turn left. */
        float angle=dir*i*.001f;
        float gravity=9.81f;
        sample(axis==1?dir:0,axis==0?dir:0,axis==2?-dir:0,
               axis==0?gravity*sinf(angle):0,axis==1?-gravity*sinf(angle):0,
               axis==2?-gravity:-gravity*cosf(angle));
        control_step();
    }
    assert(small_stool_phase()==STOOL_BALANCE);
    if(axis==1) { /* nose down -> drive forward to catch the body */
        assert(chassis_move.Wheel_Left.set_current*dir<0);
        assert(chassis_move.Wheel_Right.set_current*dir>0);
    } else {
        assert(!chassis_move.Wheel_Left.set_current && !chassis_move.Wheel_Right.set_current);
        if(axis==0) { /* left side up -> relieve left support */
            float l=fabsf(chassis_move.Joint_Left_Ahead.set_Tp);
            float r=fabsf(chassis_move.Joint_Right_Ahead.set_Tp);
            assert(dir*(r-l)>0);
        }
    }
    float motion[3]={INS_data.angle_roll,INS_data.angle_pitch,INS_data.angle_yaw};
    float rates[3]={INS_data.wx,INS_data.wy,INS_data.wz};
    for(int i=0;i<3;i++) {
        NEAR(motion[i],axis==i?-dir*count*.001f:0,.001f);
        NEAR(rates[i],axis==i?-dir:0,.001f);
    }
    NEAR(INS_data.ax,0,.002f); NEAR(INS_data.ay,0,.002f); NEAR(INS_data.az,0,.002f);
    const float *q=INS.q;
    NEAR(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3],1,1e-6f);
    if(axis==2) {
        for(int i=0;i<55;i++) sample(0,0,0,0,dir*1.0f,-9.81f);
        /* Raw mapping must be exact. During a 55 ms pulse, the gravity
           observer absorbs a small fraction of sustained acceleration. */
        NEAR(INS.Accel[0],dir,1e-6f); NEAR(INS.Accel[1],0,1e-6f);
        NEAR(INS_data.ax,dir,.06f); NEAR(INS_data.ay,0,.01f);
        NEAR(INS.MotionAccel_n[1],1,.06f); /* sideways in N but forward in B */
        for(int i=0;i<55;i++) sample(0,0,0,dir,0,-9.81f-dir*.7f);
        NEAR(INS.Accel[1],dir,1e-6f); NEAR(INS_data.ay,dir,.06f); NEAR(INS_data.az,dir*.7f,.03f);
    }

    left.speed_rads=-dir*10;
    right.speed_rads=dir*10;
    INS_data.wy=0;
    INS_data.ax=dir;
    fuse();
    NEAR(chassis_move.Leg_State.dd_x,dir,.0001f);
    INS_data.ax=0;
    for(int i=0;i<250;i++) fuse();
    assert(chassis_move.Leg_State.kf_dx*dir>0);
    for(int i=0;i<3000;i++) fuse();
    NEAR(chassis_move.Leg_State.d_x_raw,.65f*dir,.0001f);
    NEAR(chassis_move.Leg_State.kf_dx,.65f*dir,.01f);
    right.speed_rads=left.speed_rads;
    chassis_speed_calc();
    NEAR(chassis_move.Leg_State.d_x_raw,0,.0001f);
    INS_data.wy=dir;
    chassis_speed_calc();
    NEAR(chassis_move.Leg_State.d_x_raw,-.065f*dir,.0001f);
    chassis_move.chassis_mode=CHASSIS_FOLLOW_GIMBAL;
    INS_data.ax=dir;
    right.speed_rads=dir*10;
    INS_data.wy=0;
    chassis_speed_calc();
    NEAR(chassis_move.Leg_State.d_x_raw,.65f*dir,.0001f);
    NEAR(chassis_move.Leg_State.dd_x,dir,.0001f);
    ins_process_sample(NULL,NULL,0);
    assert(!ins_sample_valid);
    return 0;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    d=Path(tmp)
    for k, code in headers.items():
        (d/k).write_text(code)
    source=d/'test.c'
    source.write_text(test.replace('PARAMS',params).replace('SPEED',speed)
                      .replace('INIT',init).replace('UPDATE',update),encoding='utf-8')
    exe=d/'test.exe'
    subprocess.run(['gcc','-std=c11','-O2','-I',d,'-I',root/'Task','-I',root/'algorithm',
                    '-I',root/'application','-I',root/'application/chassis_control',source,
                    root/'algorithm/kalman_filter.c',root/'algorithm/PID.c',
                    '-I',root/'user/Small_Stool_test', root/'user/Small_Stool_test/small_stool.c',
                    root/'algorithm/LQR_K.c',root/'algorithm/rm26_leg_model.c',
                    root/'algorithm/rm26_leg_parameters.c',
                    *(matrix/f'arm_mat_{op}_f32.c' for op in ('init','mult','trans','inverse','add','sub')),
                    '-lm','-o',exe],check=True)
    for axis in range(3):
        for direction in [-1,1]:
            subprocess.run([exe,str(axis),str(direction)],check=True)
    print('PASS: BMI088 -> FLU EKF, tilt gravity removal, +/-90 deg yaw, speed KF, BAL200 wheel and hip signs')
