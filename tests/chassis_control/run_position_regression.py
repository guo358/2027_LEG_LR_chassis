from pathlib import Path
import re,subprocess,tempfile
root=Path(__file__).resolve().parents[2]
old=(root/'tests/reference/chassis_position_legacy.inc').read_text(encoding='utf8')
src=(root/'Task/chassis_task.c').read_text(encoding='utf8')
names=['chassis_clear_leg_outputs','chassis_leg_inverse_to_joint','chassis_prepare_leg_position_control','chassis_recovery_joint_control','chassis_stay_FAILING','chassis_stay_CLIMB_THE_STAIRS']
def function(src,name):
 m=re.search(r'static\s+(?:void|uint8_t)\s+'+re.escape(name)+r'\([^;]*?\)\s*\{',src,re.S)
 if not m:raise ValueError(name)
 i=m.end();d=1
 while d:
  if src[i]=='{':d+=1
  if src[i]=='}':d-=1
  i+=1
 return src[m.start():i]+'\n'
new='\n'.join(function(src,n) for n in names)
for name in names:new=re.sub(r'\b'+name+r'\b','new_'+name,new)
new=re.sub(r'\bchassis_move\b','new_move',new)
shim=r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"
#include "PID.h"
#define FALL_DOWN 0
#define LEGS_TURN 1
#define LEGS_SHORT 2
#define STANDING 2
#define ZERO_FORCE 3
#define FALLING_TO_STANDING 1
typedef struct{float Speed;} feedback_t;
typedef struct{float set_Tp;gimbal_PID_t JointAngle;pid_type_def JointSpeed;feedback_t *chassis_motor_measure;} joint_t;
typedef joint_t joint_motor_t;
typedef struct{int16_t set_current;float Tp;} wheel_t;
typedef struct{rm26_leg_model_t model;uint8_t inverse_valid;rm26_leg_status_e inverse_status;double hip_q1,hip_q2,hip_d_q1,hip_d_q2,leg_L,leg_phi0;float leg_L_set,leg_phi0_set,hip_q1_set,hip_q2_set;} Leg_state_t;
typedef struct{wheel_t Wheel_Left,Wheel_Right;joint_t Joint_Left_Ahead,Joint_Left_Back,Joint_Right_Ahead,Joint_Right_Back;Leg_state_t Left_Leg,Right_Leg;struct{double left_theta,right_theta;} Leg_State;int chassis_climb_stage,chassis_state;uint16_t ChassisClimbFallDownTime;} chassis_move_t;
typedef struct{uint8_t legL_mode;} gimbal_t;
chassis_move_t chassis_move,new_move;gimbal_t TwoBoardControlGimbal;
'''
main=r'''
#define EQ(a,b) do{if((a)!=(b)){fprintf(stderr,"case %d mismatch line %d\n",i,__LINE__);return 1;}}while(0)
int main(void){int inverse_success=0;feedback_t f[4]={{.Speed=0.1f},{.Speed=-0.2f},{.Speed=0.3f},{.Speed=-0.4f}};
 for(int i=0;i<600;i++){
  memset(&chassis_move,0,sizeof(chassis_move));chassis_move.Joint_Left_Ahead.chassis_motor_measure=&f[0];chassis_move.Joint_Left_Back.chassis_motor_measure=&f[1];chassis_move.Joint_Right_Ahead.chassis_motor_measure=&f[2];chassis_move.Joint_Right_Back.chassis_motor_measure=&f[3];
  rm26_leg_model_init(&chassis_move.Left_Leg.model,&g_rm26_leg_robot_parameters.right.linkage,&g_rm26_leg_robot_parameters.right.input[0],&g_rm26_leg_robot_parameters.right.input[1]);
  chassis_move.Right_Leg.model=chassis_move.Left_Leg.model;
  if(i%41==0)chassis_move.Left_Leg.model.valid=0;if(i%47==0)chassis_move.Right_Leg.model.valid=0;
  gimbal_PID_init(&chassis_move.Joint_Left_Ahead.JointAngle,10,0,0,0,0,0.001f,10,0);
  gimbal_PID_init(&chassis_move.Joint_Left_Back.JointAngle,10,0,0,0,0,0.001f,10,0);
  gimbal_PID_init(&chassis_move.Joint_Right_Ahead.JointAngle,10,0,0,0,0,0.001f,10,0);
  gimbal_PID_init(&chassis_move.Joint_Right_Back.JointAngle,10,0,0,0,0,0.001f,10,0);
  PID_init(&chassis_move.Joint_Left_Ahead.JointSpeed,8,0,0,0,0.001f,30,0);
  PID_init(&chassis_move.Joint_Left_Back.JointSpeed,8,0,0,0,0.001f,30,0);
  PID_init(&chassis_move.Joint_Right_Ahead.JointSpeed,8,0,0,0,0.001f,30,0);
  PID_init(&chassis_move.Joint_Right_Back.JointSpeed,8,0,0,0,0.001f,30,0);
  chassis_move.Left_Leg.hip_q1=0.1;chassis_move.Left_Leg.hip_q2=-0.3;chassis_move.Right_Leg.hip_q1=0.2;chassis_move.Right_Leg.hip_q2=-0.4;
  chassis_move.Left_Leg.hip_d_q1=0.2;chassis_move.Right_Leg.hip_d_q2=-0.1;
  chassis_move.Left_Leg.leg_L_set=chassis_move.Right_Leg.leg_L_set=(i%2)?0.12f:0.35f;
  chassis_move.Left_Leg.leg_phi0_set=1.4;chassis_move.Right_Leg.leg_phi0_set=1.5;
  chassis_move.Left_Leg.leg_phi0=1.3;chassis_move.Right_Leg.leg_phi0=1.4;
  chassis_move.Left_Leg.leg_L=chassis_move.Right_Leg.leg_L=(i%2)?0.15:0.3;
  chassis_move.Leg_State.left_theta=chassis_move.Leg_State.right_theta=(i%2)?1.4:0.9;
  chassis_move.chassis_climb_stage=i%3;chassis_move.ChassisClimbFallDownTime=i%25;TwoBoardControlGimbal.legL_mode=i%4;
  if((i%4)==1 && chassis_move.Left_Leg.model.valid && chassis_move.Right_Leg.model.valid){
    rm26_leg_pose_t pose;float dl,dt;
    if(rm26_leg_solve(&chassis_move.Right_Leg.model,1.701571f,-0.453002f,0,0,&pose,&dl,&dt)==RM26_LEG_OK){
      chassis_move.Left_Leg.hip_q2=chassis_move.Right_Leg.hip_q2=1.701571f;
      chassis_move.Left_Leg.hip_q1=chassis_move.Right_Leg.hip_q1=-0.453002f;
      chassis_move.Left_Leg.leg_L_set=chassis_move.Right_Leg.leg_L_set=pose.length;
      chassis_move.Left_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0_set=pose.theta;
    }
  }
  new_move=chassis_move;
  /* Reference uses OE=ahead/OB=back on both sides. LR left is OE=back/OB=ahead.
     Preserve identical OE, OB measurements and compare outputs in model order. */
  new_move.Left_Leg.hip_q1=chassis_move.Left_Leg.hip_q2;
  new_move.Left_Leg.hip_q2=chassis_move.Left_Leg.hip_q1;
  new_move.Left_Leg.hip_d_q1=chassis_move.Left_Leg.hip_d_q2;
  new_move.Left_Leg.hip_d_q2=chassis_move.Left_Leg.hip_d_q1;
  new_move.Joint_Left_Ahead=chassis_move.Joint_Left_Back;
  new_move.Joint_Left_Back=chassis_move.Joint_Left_Ahead;
  if(i%2){chassis_stay_FAILING();new_chassis_stay_FAILING();}else{chassis_stay_CLIMB_THE_STAIRS();new_chassis_stay_CLIMB_THE_STAIRS();}
  EQ(chassis_move.Wheel_Left.set_current,new_move.Wheel_Left.set_current);EQ(chassis_move.Wheel_Right.set_current,new_move.Wheel_Right.set_current);
  EQ(chassis_move.Joint_Left_Ahead.set_Tp,new_move.Joint_Left_Back.set_Tp);EQ(chassis_move.Joint_Left_Back.set_Tp,new_move.Joint_Left_Ahead.set_Tp);EQ(chassis_move.Joint_Right_Ahead.set_Tp,new_move.Joint_Right_Ahead.set_Tp);EQ(chassis_move.Joint_Right_Back.set_Tp,new_move.Joint_Right_Back.set_Tp);
  EQ(chassis_move.chassis_state,new_move.chassis_state);EQ(chassis_move.chassis_climb_stage,new_move.chassis_climb_stage);EQ(chassis_move.ChassisClimbFallDownTime,new_move.ChassisClimbFallDownTime);
  if(chassis_move.Left_Leg.inverse_valid && chassis_move.Right_Leg.inverse_valid) inverse_success++;
  EQ(chassis_move.Left_Leg.inverse_valid,new_move.Left_Leg.inverse_valid);EQ(chassis_move.Right_Leg.inverse_valid,new_move.Right_Leg.inverse_valid);
 }
 if(!inverse_success){fprintf(stderr,"No successful inverse cases exercised\n");return 1;}
 printf("PASS: 600 recovery/stand-preparation/stair comparisons with real inverse/PID; %d inverse successes\n",inverse_success);return 0;}
'''
with tempfile.TemporaryDirectory(prefix='position_regression_') as td:
 p=Path(td)/'position.c';exe=Path(td)/'position.exe';userlib=(root/'algorithm/user_lib.c').read_text(encoding='utf8',errors='replace')
 loop=userlib[userlib.index('float loop_fp32_constrain'):userlib.index('float fast_sqrt')]
 loop=loop[:loop.rfind('}')+1]
 p.write_text(shim+old+new+main+loop,encoding='utf8')
 (Path(td)/'main.h').write_text('#include <stdint.h>\n',encoding='utf8')
 subprocess.run(['gcc','-std=c11','-O0','-I',td,'-I',str(root/'algorithm'),str(p),str(root/'algorithm/rm26_leg_model.c'),str(root/'algorithm/rm26_leg_parameters.c'),str(root/'algorithm/PID.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
