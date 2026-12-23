from pathlib import Path
import re, subprocess, tempfile

ROOT = Path(__file__).resolve().parents[2]
legacy = (ROOT / 'tests/reference/chassis_lqr_legacy.inc').read_text(encoding='utf-8')
# Preserve the reference algorithm, changing only the old gearbox calibration.
legacy = legacy.replace('TorqueToCurrent_3508*(268/17)/13.94f', 'LR_WHEEL_CURRENT_PER_NM')
current = (ROOT / 'application/chassis_control/chassis_lqr_controller.c').read_text(encoding='utf-8')
current = re.sub(r'^#include[^\n]*\n', '', current, flags=re.M)
# Keep the original scratch globals and the extracted controller separate.
names = 'Mright Mleft UleftSpeed UrightSpeed Uyaw BlancePower RemainPower MovePower TurnPower MleftToCurrent MrightToCurrent UyawToCurrent UleftSpeedToCurrent UrightSpeedToCurrent'.split()
for n in names:
    current = re.sub(r'\b'+n+r'\b', 'new_'+n, current)
shim = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#define Maxout_3508 3.3
#include "wheel_drive.h"
#include "rm26_leg_model.h"
#define THRESHOLD 0.75f
#define CONTRACTING_LEGS 3
#define EXTENDING_LEGS 2
typedef struct { int16_t speed_rpm; } motor_measure_t;
typedef struct { const motor_measure_t *chassis_motor_measure; int16_t set_current; float Tp; } wheel_t;
typedef struct { float set_Tp; } joint_t;
typedef struct { double K[12], Tp, F, T[2], leg_phi0, leg_d_phi0; rm26_leg_model_t model; rm26_leg_pose_t model_pose; uint8_t Fn_flag; } leg_t;
typedef struct { double theta,d_theta,kf_x,kf_dx,phi,d_phi,left_theta,right_theta,left_d_theta,right_d_theta; } state_t;
typedef struct { wheel_t Wheel_Left, Wheel_Right; leg_t Left_Leg,Right_Leg; joint_t Joint_Left_Ahead,Joint_Left_Back,Joint_Right_Ahead,Joint_Right_Back; state_t Leg_State; float Yaw_turn,Coordinate_Tp,Coordinate_Tp_P,Coordinate_Tp_D,vx_set; int chassis_jump_stage; uint8_t JumpFlyFlag,ChassisPowerOutFlag; struct {float ChassisPowerPredict;} chassisPowerControl; } chassis_move_t;
typedef struct { uint8_t legL_mode; uint16_t chassis_power_limit; } TwoBoardControlGimbal_t;
typedef struct { uint8_t capEnergy; } SuperCap_t;
typedef struct { const TwoBoardControlGimbal_t *gimbal; const SuperCap_t *supercap; float x_set,dx_set,wheel_dx_limit,joint_dx_limit,pitch_balance,confidence,liftoff_detected; } chassis_lqr_context_t;
static float limit_symmetric(float x,float max){if(x>max)return max;if(x< -max)return -max;return x;}
float knn_predict(const float *s);
chassis_move_t chassis_move;
TwoBoardControlGimbal_t TwoBoardControlGimbal;
SuperCap_t SuperCap;
float x_set,dx_set,pitchToBadyBalance,OutPowerWheelDx,OutPowerJointDx,confidence,liftoff_detected;
static void Chassis_Power_Control(void);
'''
main = r'''
static int eq(double a,double b) {return (isnan(a)&&isnan(b)) || (a==b);}
#define CHECK(a,b) do {if(!eq((double)(a),(double)(b))){fprintf(stderr,"case %d line %d: %.12g != %.12g\n",i,__LINE__,(double)(a),(double)(b));return 1;}}while(0)
int main(void) {
  motor_measure_t l={120},r={-90};
  for(int i=0;i<1000;i++){
    memset(&chassis_move,0,sizeof(chassis_move));
    chassis_move.Wheel_Left.chassis_motor_measure=&l; chassis_move.Wheel_Right.chassis_motor_measure=&r;
    chassis_move.Leg_State.theta=((i%17)-8)*0.035; chassis_move.Leg_State.d_theta=((i%13)-6)*0.05;
    chassis_move.Leg_State.kf_x=0.005*(i%7); chassis_move.Leg_State.kf_dx=0.08*((i%9)-4);
    chassis_move.Leg_State.phi=0.01*((i%11)-5); chassis_move.Leg_State.d_phi=0.03*((i%7)-3);
    chassis_move.Leg_State.left_theta=0.1;chassis_move.Leg_State.right_theta=-0.15;
    chassis_move.Leg_State.left_d_theta=0.02;chassis_move.Leg_State.right_d_theta=-0.03;
    for(int k=0;k<12;k++){chassis_move.Left_Leg.K[k]=0.1*(k+1);chassis_move.Right_Leg.K[k]=0.12*(k+1);}
    chassis_move.Left_Leg.leg_phi0=1.4;chassis_move.Right_Leg.leg_phi0=1.6;
    chassis_move.Left_Leg.leg_d_phi0=0.2;chassis_move.Right_Leg.leg_d_phi0=-0.1;
    chassis_move.Left_Leg.F=-40;chassis_move.Right_Leg.F=-45;
    chassis_move.Left_Leg.model.valid=1; chassis_move.Right_Leg.model.valid=1;
    chassis_move.Left_Leg.model.input[0].torque_command_sign=1; chassis_move.Left_Leg.model.input[1].torque_command_sign=-1;
    chassis_move.Right_Leg.model.input[0].torque_command_sign=1; chassis_move.Right_Leg.model.input[1].torque_command_sign=-1;
    chassis_move.Left_Leg.model_pose.length=0.25f;chassis_move.Right_Leg.model_pose.length=0.25f;
    chassis_move.Left_Leg.model_pose.wheel_x=chassis_move.Right_Leg.model_pose.wheel_x=0.05f;
    chassis_move.Left_Leg.model_pose.wheel_y=chassis_move.Right_Leg.model_pose.wheel_y=-0.24f;
    for(int k=0;k<4;k++){chassis_move.Left_Leg.model_pose.jacobian[k]=0.1f*(k+1);chassis_move.Right_Leg.model_pose.jacobian[k]=0.09f*(k+1);}
    chassis_move.Coordinate_Tp_P=2;chassis_move.Coordinate_Tp_D=0.3;chassis_move.Yaw_turn=0.3;
    chassis_move.vx_set=(i%2)?0.2f:0.0f;chassis_move.JumpFlyFlag=(i%5)==0;
    chassis_move.chassis_jump_stage=i%4;TwoBoardControlGimbal.legL_mode=i%4;
    TwoBoardControlGimbal.chassis_power_limit=(i%3)?200:10;SuperCap.capEnergy=(i%4)?120:30;
    x_set=0.03f;dx_set=0.2f;OutPowerWheelDx=0.8f;OutPowerJointDx=1.2f;pitchToBadyBalance=0.1f;confidence=0;liftoff_detected=0;
    chassis_move_t original=chassis_move;
    chassis_lqr_context_t c={&TwoBoardControlGimbal,&SuperCap,x_set,dx_set,OutPowerWheelDx,OutPowerJointDx,pitchToBadyBalance,confidence,liftoff_detected};
    chassis_stay_STANDING(); chassis_lqr_step(&original,&c);
    CHECK(chassis_move.Wheel_Left.set_current,original.Wheel_Left.set_current);CHECK(chassis_move.Wheel_Right.set_current,original.Wheel_Right.set_current);
    /* Legacy left OE/OB was ahead/back. LR left OE/OB is back/ahead. */
    CHECK(chassis_move.Joint_Left_Ahead.set_Tp,original.Joint_Left_Back.set_Tp);CHECK(chassis_move.Joint_Left_Back.set_Tp,original.Joint_Left_Ahead.set_Tp);
    CHECK(chassis_move.Joint_Right_Ahead.set_Tp,original.Joint_Right_Ahead.set_Tp);CHECK(chassis_move.Joint_Right_Back.set_Tp,original.Joint_Right_Back.set_Tp);
    CHECK(chassis_move.chassisPowerControl.ChassisPowerPredict,original.chassisPowerControl.ChassisPowerPredict);
    CHECK(chassis_move.ChassisPowerOutFlag,original.ChassisPowerOutFlag);CHECK(confidence,c.confidence);CHECK(liftoff_detected,c.liftoff_detected);CHECK(pitchToBadyBalance,c.pitch_balance);
  }
  puts("PASS: 1000 same-input (15.76 gearing) standing, jump and power-limit comparisons (real VMC and KNN)");return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='lqr_regression_') as td:
    source = Path(td)/'regression.c'
    exe = Path(td)/'regression.exe'
    source.write_text(shim+'\n'+legacy+'\n'+current+'\n'+main,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-O0','-I',str(ROOT / 'algorithm'),'-I',str(ROOT / 'application/chassis_control'),str(source),str(ROOT / 'algorithm/rm26_leg_model.c'),str(ROOT / 'algorithm/KNN.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
