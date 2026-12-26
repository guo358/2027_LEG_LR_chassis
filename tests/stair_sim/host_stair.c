/* Host-only peripheral shim. build_host() in dynamics.py inserts the firmware text. */
#include <math.h>
#include <string.h>
#include "rm26_leg_parameters.h"
#include "ClimbKNN.h"
#define CHASSIS_STAIR_DRIVE_ENABLE 1
enum {CHASSIS_INPUT_OFF,CHASSIS_INPUT_CAN,CHASSIS_ZERO_FORCE,CHASSIS_RL_CONTROL,
      CLIMB_THE_STAIRS,ZERO_FORCE,STANDING,FALL_DOWN,LEGS_TURN,LEGS_SHORT,
      CHASSIS_OWNER_POSITION,CHASSIS_OWNER_RL,CHASSIS_OUTPUT_OK,
      RL_PHASE_ACTIVE,RL_PHASE_TRIP};
#define RL_DEFAULT_HEIGHT_M 0.3f
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10
typedef struct {float angle_pitch,angle_roll,wy,wz,ax,az;} INS_data_t;
typedef struct {float Position,Speed,Torque,speed_rads;int Status;} Joint_Motor_t;
typedef struct {Joint_Motor_t *chassis_motor_measure;float set_Tp;} joint_motor_t;
typedef struct {double leg_L,leg_phi0,leg_d_L,hip_q1,hip_q2;float leg_L_set,leg_phi0_set,hip_q1_set,hip_q2_set;
    int inverse_status,inverse_valid,model_valid;rm26_leg_model_t model;} Leg_state_t;
typedef struct {double kf_dx,wheel_dx,wheel_dx_Gap;} state_t;
typedef struct {int mode,legL_mode;} TwoBoardControlGimbal_t;
typedef struct {int chassis_mode,chassis_state,chassis_climb_stage;float ClimbFlag,vx_set,wz_set,L_set;
    Leg_state_t Left_Leg,Right_Leg;state_t Leg_State;
    joint_motor_t Joint_Left_Back,Joint_Left_Ahead,Joint_Right_Ahead,Joint_Right_Back,Wheel_Left,Wheel_Right;} chassis_move_t;
typedef struct {int owner,source;uint32_t tick;float joint[4];} chassis_output_snapshot_t;
static int chassis_selected_source=CHASSIS_INPUT_CAN;
static struct {float ramp_scale;} g_chassis_rl_ctrl={1};
static INS_data_t imu;
static int INS_balance_read(INS_data_t *i){*i=imu;return 1;}
static int chassis_motors_ready(void){return 1;}
static int chassis_rl_controller_phase(void){return RL_PHASE_ACTIVE;}
static int chassis_rl_shadow_is_jumping(void){return 0;}
static void chassis_control_set_owner(int owner){}
static void chassis_rl_request_righting(void){}
static int chassis_last_sent(chassis_output_snapshot_t *p){return -1;}
static int xTaskGetTickCount(void){return 0;}
/* INSERT_LR */
static chassis_move_t car;
static Joint_Motor_t motors[4];
static TwoBoardControlGimbal_t cmd;
__declspec(dllexport) void begin(int h,double speed,double *pre){
    memset(&car,0,sizeof(car)); reset(&car);
    car.chassis_mode=CHASSIS_RL_CONTROL;cmd=(TwoBoardControlGimbal_t){7,h==150?1:3};
    car.Joint_Left_Back.chassis_motor_measure=motors;
    car.Joint_Left_Ahead.chassis_motor_measure=motors+1;
    car.Joint_Right_Ahead.chassis_motor_measure=motors+2;
    car.Joint_Right_Back.chassis_motor_measure=motors+3;
    for(int i=0;i<2;i++){
        const rm26_leg_side_parameters_t *p=i?&g_rm26_leg_robot_parameters.right:&g_rm26_leg_robot_parameters.left;
        Leg_state_t *leg=i?&car.Right_Leg:&car.Left_Leg;
        rm26_leg_model_init(&leg->model,&p->linkage,p->input,p->input+1);
    }
    start_attempt(cmd.legL_mode,0);st.speed=speed;
    for(int i=0;i<4;i++) st.tau[i]=clip(pre[i],MAX_TAU_NM);
    g_stair.length_ref=LONG_M;g_stair.angle_ref=0;enter(STAIR_CONTACT,0);
}
__declspec(dllexport) void tick(int ms,double *x,double *out){
    for(int j=0;j<4;j++) motors[j]=(Joint_Motor_t){x[j],x[4+j],x[8+j],0,1};
    imu=(INS_data_t){-x[12],0,-x[13],0,x[14],x[15]};
    for(int i=0;i<2;i++){
        Leg_state_t *leg=i?&car.Right_Leg:&car.Left_Leg;
        Joint_Motor_t *q=motors+2*i;
        leg->hip_q1=q[i].Position;leg->hip_q2=q[1-i].Position;
        rm26_leg_pose_t pose={0};float dl=0,da=0;
        leg->model_valid=rm26_leg_solve(&leg->model,q[0].Position,q[1].Position,q[0].Speed,q[1].Speed,&pose,&dl,&da)==0;
        leg->leg_L=pose.length;leg->leg_phi0=pose.theta;leg->leg_d_L=dl;
    }
    int drive=chassis_stair_prepare(&car,&cmd,ms);
    joint_motor_t *joints[]={&car.Joint_Left_Back,&car.Joint_Left_Ahead,&car.Joint_Right_Ahead,&car.Joint_Right_Back};
    for(int j=0;j<4;j++) joints[j]->set_Tp=0;
    if(drive==STAIR_POSITION) chassis_stair_apply(&car);
    for(int j=0;j<4;j++) out[j]=joints[j]->set_Tp;
    out[4]=g_stair.stage;out[5]=g_stair.fault;out[6]=g_stair.forward_m;
    out[7]=g_stair.angle_ref;out[8]=g_stair.length_ref;out[9]=g_stair.left_angle;
    out[10]=car.Left_Leg.leg_L;
}
