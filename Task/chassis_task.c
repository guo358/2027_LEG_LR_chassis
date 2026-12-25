#include "chassis_control.h"
#include "Small_Stool_test/small_stool.h"
#include "chassis_lqr_controller.h"
#include "chassis_rl_controller.h"
#include "chassis_rl_shadow.h"
#include "chassis_task.h"
#include "remote_control.h"
#include "user_lib.h"
#include "detect_task.h"
#include "Freertos.h"
#include "task.h"
#include "CAN_receive.h"
#include "chassis_behaviour.h"
#include "math.h"
#include "LQR_K.h"
#include "rm26_leg_parameters.h"
#include "BMI088driver.h"
#include "INS_task.h"
#include "arm_math.h"
#include "kalman_filter.h"

#include "KNN.h"
#include "ClimbKNN.h"

chassis_move_t chassis_move;//底盘运动数据
static uint8_t recovery_rl_handoff;
extern TwoBoardControlGimbal_t TwoBoardControlGimbal;

static void chassis_init(void);
static void chassis_feedback_update(void);
static void chassis_set_mode(void);
static void chassis_set_contorl(void);
/**
 * @brief  底盘主控制循环：按当前模式与状态调度不同控制分支
 * @note   每周期调用：先做腿部模型有效性保护，再计算支撑力 F、LQR 增益 K
 *         与转向力矩，最后依据 chassis_state 分派到对应控制函数
 */
/**
 * @brief  底盘主控制循环：按当前模式与状态调度不同控制分支
 * @note   每周期调用：先做腿部模型有效性保护，再计算支撑力 F、LQR 增益 K
 *         与转向力矩，最后依据 chassis_state 分派到对应控制函数
 */
static void chassis_control_loop(void);
static void chassis_Fn_calc(void);

KalmanFilter_t BodyMotionEstimation;
//状态向量x=[v a],量测向量z=[v a]
float MotionEstimation_P[4]={	1.0f,		0.0f,			//[1 0
								0.0f,		1.0f,		};	//	0 1]
float MotionEstimation_F[4]={	1.0f,		0.001f,			//[1 t
								0.0f,		1.0f,		};	//	0 1]
float MotionEstimation_H[4]={	1.0f,		0.0f,
								0.0f,		1.0f,		};	//不变
float MotionEstimation_Q[4]={	0.1f,		0.0f,			//[速度过程噪声       0	
								0.0f,		0.1f,		};	//       0       加速度过程噪声]Q_a要大，相信加速度从而实现滤掉打滑
/* Legacy tuning: Raa=1e12 makes the velocity estimate wheel-dominated. */
float MotionEstimation_R[4]={	100.0f,		0.00f,			 //[速度测量噪声       0	
								0.0f,		1000000000000.0f,	};   //       0       加速度测量噪声]

//腿长平均值算LQR
float Leg_L;
//设置控制量
float x_set;
float dx_set;
								
//roll轴补偿力								
float stab_roll_F=0;
float Forward_F_Right;
float Forward_F_Left;								
static void chassis_speed_calc(void);
static void chassis_stay_PID_CONTROL_LEG_AND_WHEEL(void);
static void chassis_stay_FAILING(void);
static void chassis_stay_ZERO_FORCE(void);
static void chassis_jump_set(void);
static void chassis_get_F(void);
static void chassis_stay_CLIMB_THE_STAIRS(void);
static uint8_t chassis_leg_inverse_to_joint(Leg_state_t *leg);
static uint8_t chassis_prepare_leg_position_control(void);
static void chassis_clear_leg_outputs(void);
//旋转离心力补偿
float FnForFa=0;
float LeftFnForFa=0;
float RightFnForFa=0;
//跳跃补偿力							
float JumpThetaToMid=0;
//气弹簧力
float LeftSpringForceForV=0;
float LeftSpringForceForTp=0;
float RightSpringForceForV=0;
float RightSpringForceForTp=0;

#define GasSpringTempAngle 0.2443f
float LeftGasSpringLegToAngle=0;
float LeftGasSpringL=0; 
float LeftGasSpringForceForV=0; 

float RightGasSpringLegToAngle=0;
float RightGasSpringL=0; 
float RightGasSpringForceForV=0; 

float last_rightTp=0;
float last_leftTp=0;

//一点补偿让身体平衡
float pitchToBadyBalance=0.10;//0.12后退则补偿为正，前进补偿给负

float liftoff_detected=0;
float confidence=0;

float OutPowerWheelDx;
float OutPowerJointDx;
void chassis_task(void *pvParameters)
{
  //空闲一段时间
  vTaskDelay(CHASSIS_TASK_INIT_TIME);
  //底盘初始化
  chassis_init();
  //判断底盘电机是否都在线
   while (toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE) || toe_is_error(CHASSIS_MOTOR3_TOE) || toe_is_error(CHASSIS_MOTOR4_TOE) || toe_is_error(CHASSIS_MOTOR5_TOE) || toe_is_error(CHASSIS_MOTOR6_TOE))
   {
    vTaskDelay(CHASSIS_CONTROL_TIME_MS);
   }
   
  chassis_rl_shadow_start();
  while (1)
  {
    chassis_control_cycle_begin();
    //设置底盘控制模式
    chassis_set_mode();
    //底盘数据更新
    chassis_feedback_update();
    //底盘控制量设置
    chassis_set_contorl();
    //底盘控制
        chassis_control_capture(&chassis_move);
        chassis_control_run(chassis_control_loop);
        chassis_control_publish(&chassis_move);
	//当有一个关节电机不正常则重新初始化
	if(chassis_move.Joint_Left_Ahead.chassis_motor_measure->Status!=1||
		 chassis_move.Joint_Left_Back.chassis_motor_measure->Status!=1||
		 chassis_move.Joint_Right_Ahead.chassis_motor_measure->Status!=1||
		 chassis_move.Joint_Right_Back.chassis_motor_measure->Status!=1)
   {
	//关节电机初始化
	Joint_motor_Init();
   }
	
    //系统延时
   vTaskDelay(CHASSIS_CONTROL_TIME_MS);
  }
}

static void chassis_init(void)
{
	//速度估计卡尔曼
	Kalman_Filter_Init(&BodyMotionEstimation,2,0,2);
	memcpy(BodyMotionEstimation.P_data,MotionEstimation_P,sizeof(MotionEstimation_P));
	memcpy(BodyMotionEstimation.F_data,MotionEstimation_F,sizeof(MotionEstimation_F));
	memcpy(BodyMotionEstimation.H_data,MotionEstimation_H,sizeof(MotionEstimation_H));
	memcpy(BodyMotionEstimation.Q_data,MotionEstimation_Q,sizeof(MotionEstimation_Q));
	memcpy(BodyMotionEstimation.R_data,MotionEstimation_R,sizeof(MotionEstimation_R));
	//通过指针获取各个电机数据
	chassis_move.Wheel_Left.chassis_motor_measure=get_wheel_left_measure_point();
	chassis_move.Wheel_Right.chassis_motor_measure=get_wheel_right_measure_point();
	chassis_move.Joint_Left_Ahead.chassis_motor_measure=get_joint_left_ahead_measure_point();
	chassis_move.Joint_Left_Back.chassis_motor_measure=get_joint_left_back_measure_point();
	chassis_move.Joint_Right_Ahead.chassis_motor_measure=get_joint_right_ahead_measure_point();
	chassis_move.Joint_Right_Back.chassis_motor_measure=get_joint_right_back_measure_point();
	// RM26 CAD 闭链解析模型。任一侧未配置时禁止完整底盘输出。
	(void)rm26_leg_model_init(
		&chassis_move.Left_Leg.model,
		&g_rm26_leg_robot_parameters.left.linkage,
		&g_rm26_leg_robot_parameters.left.input[0],
		&g_rm26_leg_robot_parameters.left.input[1]);
	(void)rm26_leg_model_init(
		&chassis_move.Right_Leg.model,
		&g_rm26_leg_robot_parameters.right.linkage,
		&g_rm26_leg_robot_parameters.right.input[0],
		&g_rm26_leg_robot_parameters.right.input[1]);
	chassis_move.Left_Leg.model_valid = 0U;
	chassis_move.Right_Leg.model_valid = 0U;
	chassis_move.Left_Leg.inverse_valid = 0U;
	chassis_move.Right_Leg.inverse_valid = 0U;
	//腿长PID
	PID_init(&chassis_move.Right_Leg.L_PID,JOINT_CURRENT_KP,JOINT_CURRENT_KI,JOINT_CURRENT_KD,JOINT_CURRENT_I_BAND,JOINT_CURRENT_DT,JOINT_CURRENT_MAX_OUT,JOINT_CURRENT_MAX_IOUT);
	PID_init(&chassis_move.Left_Leg.L_PID,JOINT_CURRENT_KP,JOINT_CURRENT_KI,JOINT_CURRENT_KD,JOINT_CURRENT_I_BAND,JOINT_CURRENT_DT,JOINT_CURRENT_MAX_OUT,JOINT_CURRENT_MAX_IOUT);
	gimbal_PID_init(&chassis_move.Joint_Right_Ahead.JointAngle,JOINT_Angle_KP,JOINT_Angle_KI,JOINT_Angle_KD,JOINT_Angle_KF,JOINT_Angle_I_BAND,JOINT_Angle_DT,JOINT_Angle_MAX_OUT,JOINT_Angle_MAX_IOUT);//5,0,0,0,0,0.001,5,
	PID_init(&chassis_move.Joint_Right_Ahead.JointSpeed,JOINT_Speed_KP,JOINT_Speed_KI,JOINT_Speed_KD,JOINT_Speed_I_BAND,JOINT_Speed_DT,JOINT_Speed_MAX_OUT,JOINT_Speed_MAX_IOUT);//10,0,0,0,0.001,30,0
	gimbal_PID_init(&chassis_move.Joint_Right_Back.JointAngle,JOINT_Angle_KP,JOINT_Angle_KI,JOINT_Angle_KD,JOINT_Angle_KF,JOINT_Angle_I_BAND,JOINT_Angle_DT,JOINT_Angle_MAX_OUT,JOINT_Angle_MAX_IOUT);
	PID_init(&chassis_move.Joint_Right_Back.JointSpeed,JOINT_Speed_KP,JOINT_Speed_KI,JOINT_Speed_KD,JOINT_Speed_I_BAND,JOINT_Speed_DT,JOINT_Speed_MAX_OUT,JOINT_Speed_MAX_IOUT);
	gimbal_PID_init(&chassis_move.Joint_Left_Ahead.JointAngle,JOINT_Angle_KP,JOINT_Angle_KI,JOINT_Angle_KD,JOINT_Angle_KF,JOINT_Angle_I_BAND,JOINT_Angle_DT,JOINT_Angle_MAX_OUT,JOINT_Angle_MAX_IOUT);
	PID_init(&chassis_move.Joint_Left_Ahead.JointSpeed,JOINT_Speed_KP,JOINT_Speed_KI,JOINT_Speed_KD,JOINT_Speed_I_BAND,JOINT_Speed_DT,JOINT_Speed_MAX_OUT,JOINT_Speed_MAX_IOUT);
	gimbal_PID_init(&chassis_move.Joint_Left_Back.JointAngle,JOINT_Angle_KP,JOINT_Angle_KI,JOINT_Angle_KD,JOINT_Angle_KF,JOINT_Angle_I_BAND,JOINT_Angle_DT,JOINT_Angle_MAX_OUT,JOINT_Angle_MAX_IOUT);
	PID_init(&chassis_move.Joint_Left_Back.JointSpeed,JOINT_Speed_KP,JOINT_Speed_KI,JOINT_Speed_KD,JOINT_Speed_I_BAND,JOINT_Speed_DT,JOINT_Speed_MAX_OUT,JOINT_Speed_MAX_IOUT);
	//防劈叉PD
	chassis_move.Coordinate_Tp_P=COORDINATE_TP_P;
	chassis_move.Coordinate_Tp_D=COORDINATE_TP_D;
	//转向力矩的P
	chassis_move.Yaw_turn_P=YAW_TURN_P;
	//腿长初始设置
	chassis_move.Left_Leg.leg_L_set=CHASSIS_LEG_MIN;
	chassis_move.Right_Leg.leg_L_set=CHASSIS_LEG_MIN;
	chassis_move.L_set=CHASSIS_LEG_MIN;
	chassis_move.Left_Leg.leg_phi0_set=1.57;
	chassis_move.Right_Leg.leg_phi0_set=1.57;
	//初始化为无力模式
	chassis_move.chassis_mode = CHASSIS_ZERO_FORCE;
	//底盘数据获取
	chassis_feedback_update();
	//跳跃相关初始化
	chassis_move.chassis_jump_stage=SQUAT_DOWN;
	chassis_move.ClimbTheStairsFlag=0;
	//爬台阶相关初始化
	chassis_move.chassis_climb_stage=FALL_DOWN;
	chassis_move.ChassisClimbFallDownTime=0;
	//变速小陀螺相关初始化
	chassis_move.TopSwitchTime=0;
	
	chassis_move.ClimbFlag=0;
	impact_detector_init();
	chassis_move.AutoSave=0;
   //强行保证复位后时电机使能
   while (chassis_move.Joint_Left_Ahead.chassis_motor_measure->Status!=1||
		  chassis_move.Joint_Left_Back.chassis_motor_measure->Status!=1||
		  chassis_move.Joint_Right_Ahead.chassis_motor_measure->Status!=1||
		  chassis_move.Joint_Right_Back.chassis_motor_measure->Status!=1)
   {
	//关节电机初始化
	Joint_motor_Init();
	vTaskDelay(CHASSIS_CONTROL_TIME_MS);
   }
}

static void chassis_feedback_update(void)
{	
	rm26_leg_status_e left_model_status;
	rm26_leg_status_e right_model_status;
	float left_d_L;
	float left_d_theta;
	float right_d_L;
	float right_d_theta;
	/*左右腿坐标系统一朝y轴，四指的方向是减小方向*/
	//底盘腿长状态
	/*
	 * hip_q1/hip_q2 保留原始编码器的 CAN 顺序：后电机/前电机。
	 * 左腿模型顺序为后/前（OE/OB），右腿模型顺序为前/后。
	 */
	chassis_move.Left_Leg.hip_q1 =
		chassis_move.Joint_Left_Back.chassis_motor_measure->Position;
	chassis_move.Left_Leg.hip_q2 =
		chassis_move.Joint_Left_Ahead.chassis_motor_measure->Position;
	chassis_move.Left_Leg.hip_d_q1 =
		chassis_move.Joint_Left_Back.chassis_motor_measure->Speed;
	chassis_move.Left_Leg.hip_d_q2 =
		chassis_move.Joint_Left_Ahead.chassis_motor_measure->Speed;
	left_model_status = rm26_leg_solve(
		&chassis_move.Left_Leg.model,
		(float)chassis_move.Left_Leg.hip_q1,
		(float)chassis_move.Left_Leg.hip_q2,
		(float)chassis_move.Left_Leg.hip_d_q1,
		(float)chassis_move.Left_Leg.hip_d_q2,
		&chassis_move.Left_Leg.model_pose,
		&left_d_L,
		&left_d_theta);

	chassis_move.Right_Leg.hip_q1 =
		chassis_move.Joint_Right_Back.chassis_motor_measure->Position;
	chassis_move.Right_Leg.hip_q2 =
		chassis_move.Joint_Right_Ahead.chassis_motor_measure->Position;
	chassis_move.Right_Leg.hip_d_q1 =
		chassis_move.Joint_Right_Back.chassis_motor_measure->Speed;
	chassis_move.Right_Leg.hip_d_q2 =
		chassis_move.Joint_Right_Ahead.chassis_motor_measure->Speed;
	right_model_status = rm26_leg_solve(
		&chassis_move.Right_Leg.model,
		(float)chassis_move.Right_Leg.hip_q2,
		(float)chassis_move.Right_Leg.hip_q1,
		(float)chassis_move.Right_Leg.hip_d_q2,
		(float)chassis_move.Right_Leg.hip_d_q1,
		&chassis_move.Right_Leg.model_pose,
		&right_d_L,
		&right_d_theta);

	chassis_move.Left_Leg.model_valid =
		(uint8_t)(left_model_status == RM26_LEG_OK);
	chassis_move.Right_Leg.model_valid =
		(uint8_t)(right_model_status == RM26_LEG_OK);
	chassis_move.Left_Leg.model_status = left_model_status;
	chassis_move.Right_Leg.model_status = right_model_status;
	if (chassis_move.Left_Leg.model_valid) {
		chassis_move.Left_Leg.leg_L = chassis_move.Left_Leg.model_pose.length;
		chassis_move.Left_Leg.leg_phi0 = chassis_move.Left_Leg.model_pose.theta;
		chassis_move.Left_Leg.leg_d_L = left_d_L;
		chassis_move.Left_Leg.leg_d_phi0 = left_d_theta;
	} else {
		chassis_move.Left_Leg.leg_L = 0.0;
		chassis_move.Left_Leg.leg_phi0 = 0.0;
		chassis_move.Left_Leg.leg_d_L = 0.0;
		chassis_move.Left_Leg.leg_d_phi0 = 0.0;
	}
	if (chassis_move.Right_Leg.model_valid) {
		chassis_move.Right_Leg.leg_L = chassis_move.Right_Leg.model_pose.length;
		chassis_move.Right_Leg.leg_phi0 = chassis_move.Right_Leg.model_pose.theta;
		chassis_move.Right_Leg.leg_d_L = right_d_L;
		chassis_move.Right_Leg.leg_d_phi0 = right_d_theta;
	} else {
		chassis_move.Right_Leg.leg_L = 0.0;
		chassis_move.Right_Leg.leg_phi0 = 0.0;
		chassis_move.Right_Leg.leg_d_L = 0.0;
		chassis_move.Right_Leg.leg_d_phi0 = 0.0;
	}
		/*更新状态空间*/
	//更新模型二阶倒立摆的一阶倾角（腿）
	chassis_move.Leg_State.left_theta=rad_format((chassis_move.Left_Leg.leg_phi0-1.57f)-INS_data.angle_pitch);
	chassis_move.Leg_State.left_d_theta=chassis_move.Left_Leg.leg_d_phi0-INS_data.wy;
	chassis_move.Leg_State.right_theta=rad_format(((chassis_move.Right_Leg.leg_phi0-1.57f))-INS_data.angle_pitch);
	chassis_move.Leg_State.right_d_theta=((chassis_move.Right_Leg.leg_d_phi0))-INS_data.wy;
	chassis_move.Leg_State.theta=rad_format(-INS_data.angle_pitch+((chassis_move.Left_Leg.leg_phi0-1.57f)+(chassis_move.Right_Leg.leg_phi0-1.57f))/2);//使电机旋转角度符合模型
	chassis_move.Leg_State.d_theta=-INS_data.wy+(chassis_move.Left_Leg.leg_d_phi0+(chassis_move.Right_Leg.leg_d_phi0))/2;//INS_data.wy;
	//更新模型二阶倒立摆的二阶倾角（机体）
	chassis_move.Leg_State.phi=INS_data.angle_pitch;
	chassis_move.Leg_State.d_phi=INS_data.wy;
	//更新速度融合原始值
	chassis_speed_calc();
	//速度融合
	if (chassis_move.chassis_mode == CHASSIS_ZERO_FORCE ||
        chassis_move.chassis_mode == CHASSIS_HEIGHT_TEST)
	{
		chassis_move.Leg_State.kf_x=0;
		chassis_move.Leg_State.kf_dx=0;
		chassis_move.Leg_State.d_x_raw=0;
		BodyMotionEstimation.MeasuredVector[0]=0;
		BodyMotionEstimation.MeasuredVector[1]=0;
		Kalman_Filter_Update(&BodyMotionEstimation);
	}
	else
	{
		BodyMotionEstimation.MeasuredVector[0]=chassis_move.Leg_State.d_x_raw;
		BodyMotionEstimation.MeasuredVector[1]=chassis_move.Leg_State.dd_x;
		Kalman_Filter_Update(&BodyMotionEstimation);
		chassis_move.Leg_State.kf_dx=BodyMotionEstimation.FilteredValue[0];
	}
	/*控速度控位移QR参数是差不多的，但是控速度手感更好，控位移起初调试的时候好用*/
	
	//控位移，相当于PD控制
//	chassis_move.Leg_State.kf_x+=chassis_move.Leg_State.kf_dx*0.001f;
//	x_set=x_set+chassis_move.vx_set*0.001f;
//	dx_set=0;
	//控速度，相当于PI控制
	if(fabs(chassis_move.Leg_State.kf_dx)<=0.1f)
	{	
	chassis_move.Leg_State.kf_x+=chassis_move.Leg_State.kf_dx*0.001f;
	}
	else
	{
	chassis_move.Leg_State.kf_x=0;
	}
/////////////////////////最后来不及细弄功率控制的下限方案//////////////////////
	//这个是我为了防止超功率，对速度项的最大限制
	if(chassis_move.ChassisPowerOutFlag)
	{
		OutPowerWheelDx=0.4;
		OutPowerJointDx=0.6;
	}
	else
	{
		OutPowerWheelDx=0.8;
		OutPowerJointDx=1.2;
	}
	//这个是我为了防止超功率，对速度set的最大限制
	if(chassis_move.ChassisPowerOutFlag)
	{
		dx_set=limit_symmetric(chassis_move.vx_set,1.3);
		if(SuperCap.capEnergy>100&&chassis_move.vx_set==0)
		{
		chassis_move.ChassisPowerOutFlag=0;
		}
	}
	else
	{
		dx_set=chassis_move.vx_set;
	}
///////////////////////////////////////////////////////////////////////////////
	//支持力计算
	chassis_Fn_calc();
}

static void chassis_set_mode(void)
{
    chassis_input_source_t previous = chassis_selected_source;
    chassis_mode_e previous_mode = chassis_move.chassis_mode;
    chassis_input_select(&TwoBoardControlGimbal);
    if (previous != chassis_selected_source) {
        recovery_rl_handoff = 0U;
        if (previous == CHASSIS_INPUT_HOLD || chassis_selected_source == CHASSIS_INPUT_HOLD) {
            small_stool_reset();
            chassis_move.Leg_State.kf_x = chassis_move.Leg_State.kf_dx = 0.0;
            BodyMotionEstimation.xhat_data[0] = BodyMotionEstimation.xhat_data[1] = 0.0f;
        }
        if (previous == CHASSIS_INPUT_RL_SPIN || chassis_selected_source == CHASSIS_INPUT_RL_SPIN ||
            previous == CHASSIS_INPUT_LOCAL || chassis_selected_source == CHASSIS_INPUT_LOCAL ||
            previous == CHASSIS_INPUT_CAN   || chassis_selected_source == CHASSIS_INPUT_CAN   ||
            chassis_selected_source == CHASSIS_INPUT_OFF) {
            chassis_rl_controller_reset();
        }
        /* Discard latched actions and the previous owner's speed before feedback. */
        chassis_move.vx_set = chassis_move.wz_set = 0.0f;
        stab_roll_F = Forward_F_Right = Forward_F_Left = 0.0f;
        chassis_move.Left_Leg.F = chassis_move.Right_Leg.F = 0.0f;
        chassis_move.JumpFlag = chassis_move.JumpFlyFlag = 0;
        chassis_move.JumpF = 0.0f;
        chassis_move.JumpFlyTime = 0;
        chassis_move.chassis_jump_stage = SQUAT_DOWN;
        chassis_move.ClimbTheStairsFlag = 0;
        chassis_move.ChassisClimbFallDownTime = chassis_move.ClimbTime = 0;
        chassis_move.chassis_climb_stage = FALL_DOWN;
        chassis_move.UpFlag = 0;
        if (chassis_move.chassis_state == FOOT_HOLD ||
            chassis_move.chassis_state == CLIMB_THE_STAIRS) {
            chassis_move.chassis_state = ZERO_FORCE;
            chassis_move.chassis_mode = CHASSIS_ZERO_FORCE;
        }
    }
    chassis_behaviour_mode_set(&chassis_move);
#if CHASSIS_RL_CONTROL_ENABLE
    /* Preserve the existing zero-force -> local and CAN 7/9 recovery entries. */
    uint8_t can_recover = chassis_selected_source == CHASSIS_INPUT_CAN &&
        (TwoBoardControlGimbal.mode == 7 || TwoBoardControlGimbal.mode == 9);
    if (!can_recover) recovery_rl_handoff = 0U;
    if (previous_mode == CHASSIS_ZERO_FORCE &&
        (chassis_selected_source == CHASSIS_INPUT_LOCAL || can_recover)) {
        recovery_rl_handoff = can_recover;
        chassis_rl_request_righting();
    }
    if (recovery_rl_handoff) chassis_move.chassis_mode = CHASSIS_RL_CONTROL;
#endif
}

static void chassis_set_contorl(void)
{
  chassis_behaviour_control_set(&chassis_move);
  if (chassis_move.chassis_mode == CHASSIS_RL_CONTROL &&
      chassis_rl_controller_phase() == RL_PHASE_RIGHTING) {
      chassis_move.vx_set = chassis_move.wz_set = 0.f;
      chassis_move.L_set = RL_DEFAULT_HEIGHT_M;
      chassis_move.Left_Leg.leg_L_set = chassis_move.Right_Leg.leg_L_set = RL_DEFAULT_HEIGHT_M;
      chassis_move.JumpFlag = chassis_move.ClimbTheStairsFlag = 0;
  }
}

static void chassis_clear_leg_outputs(void)
{
	chassis_move.Wheel_Left.set_current = 0;
	chassis_move.Wheel_Right.set_current = 0;
	chassis_move.Wheel_Left.Tp = 0.0f;
	chassis_move.Wheel_Right.Tp = 0.0f;
	chassis_move.Joint_Left_Ahead.set_Tp = 0.0f;
	chassis_move.Joint_Left_Back.set_Tp = 0.0f;
	chassis_move.Joint_Right_Ahead.set_Tp = 0.0f;
	chassis_move.Joint_Right_Back.set_Tp = 0.0f;
}

static uint8_t chassis_leg_inverse_to_joint(Leg_state_t *leg)
{
	float q1_set;
	float q2_set;
	rm26_leg_status_e status;

	leg->inverse_valid = 0U;
	status = rm26_leg_inverse(
		&leg->model,
		(float)leg->leg_L_set,
		(float)leg->leg_phi0_set,
		(float)(leg == &chassis_move.Left_Leg ? leg->hip_q1 : leg->hip_q2),
		(float)(leg == &chassis_move.Left_Leg ? leg->hip_q2 : leg->hip_q1),
		&q1_set,
		&q2_set);
	leg->inverse_status = status;
	if (status != RM26_LEG_OK) {
		leg->hip_q1_set = (float)leg->hip_q1;
		leg->hip_q2_set = (float)leg->hip_q2;
		return 0U;
	}

	/* Left OE/OB is back/ahead; right OE/OB is ahead/back. */
	leg->hip_q1_set = (leg == &chassis_move.Left_Leg) ? q1_set : q2_set;
	leg->hip_q2_set = (leg == &chassis_move.Left_Leg) ? q2_set : q1_set;
	leg->inverse_valid = 1U;
	return 1U;
}

static uint8_t chassis_prepare_leg_position_control(void)
{
	uint8_t right_ok;
	uint8_t left_ok;

	right_ok = chassis_leg_inverse_to_joint(&chassis_move.Right_Leg);
	left_ok = chassis_leg_inverse_to_joint(&chassis_move.Left_Leg);
	if (!right_ok || !left_ok) {
		chassis_move.Joint_Left_Ahead.set_Tp = 0.0f;
		chassis_move.Joint_Left_Back.set_Tp = 0.0f;
		chassis_move.Joint_Right_Ahead.set_Tp = 0.0f;
		chassis_move.Joint_Right_Back.set_Tp = 0.0f;
		return 0U;
	}

	return 1U;
}

static void chassis_control_loop(void)
{
    /* Clear all six channels before returning or applying a hold command. */
    if (chassis_move.chassis_mode == CHASSIS_FOOT_HOLD) {
        chassis_clear_leg_outputs();
        if (chassis_move.last_chassis_mode == CHASSIS_FOOT_HOLD)
            small_stool_balance(&chassis_move);
        return;
    }
    if (chassis_move.chassis_mode == CHASSIS_ZERO_FORCE) {
        chassis_clear_leg_outputs();
        chassis_rl_controller_reset();
        return;
    }
    if (chassis_move.chassis_mode == CHASSIS_RL_CONTROL) {
        chassis_clear_leg_outputs();
        if (chassis_move.last_chassis_mode == CHASSIS_RL_CONTROL ||
            chassis_rl_controller_phase() == RL_PHASE_RIGHTING)
            chassis_rl_controller_step(&chassis_move);
        else
            chassis_rl_controller_reset();
        return;
    }
	if (!chassis_move.Left_Leg.model_valid || !chassis_move.Right_Leg.model_valid) {
		chassis_clear_leg_outputs();
		return;
	}
    if (chassis_move.chassis_mode == CHASSIS_HEIGHT_TEST) {
        chassis_clear_leg_outputs();
        if (chassis_move.last_chassis_mode == CHASSIS_HEIGHT_TEST)
            small_stool_apply(&chassis_move);
        return;
    }
	//计算出支持力F
	chassis_get_F();
	//通过腿长求增益矩阵K
	LQR_K(Leg_L,chassis_move.Left_Leg.K);
	LQR_K(Leg_L,chassis_move.Right_Leg.K);
	//设置转向力矩
	//看操作手意思是否需要底盘跟随云台更快
	chassis_move.Yaw_turn=limit_symmetric(4*(chassis_move.Yaw_turn_P*(0-TwoBoardControlGimbal.relative_angle_yaw)-INS_data.wz),4.0f);//Kp控制旋转（需要闭环，闭环实现即转即停）
//	chassis_move.Yaw_turn=limit_symmetric(4*(TwoBoardControlGimbal.vy_set*2-INS_data.wz),2.0f);//Kp控制旋转（需要闭环，闭环实现即转即停），单闭环，无双板时可用
	if(chassis_move.chassis_mode==CHASSIS_TOP)
	{
		chassis_move.Yaw_turn=limit_symmetric(2*(chassis_move.wz_set-INS_data.wz),4.0f);//后面扭矩会除以2分配给轮毂，所以max可以是2倍的轮毂最大扭矩，但是out越大越消耗功率，看自己决定，当时我一级时功率不够用，急的改小了
	}  
	
			/*根据状态控制电机*/
	if(chassis_move.chassis_mode==CHASSIS_FOLLOW_GIMBAL||chassis_move.chassis_mode==CHASSIS_TOP)
	{
		
				if(toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE) || toe_is_error(CHASSIS_MOTOR3_TOE) || toe_is_error(CHASSIS_MOTOR4_TOE) || toe_is_error(CHASSIS_MOTOR5_TOE) || toe_is_error(CHASSIS_MOTOR6_TOE))
				{
					chassis_move.chassis_state=ZERO_FORCE;
				}		
		//这个注释用于强行进入某个模式
		//chassis_move.chassis_state=PID_CONTROL_LEG_AND_WHEEL;
		switch(chassis_move.chassis_state)
		{
			case STANDING:
			{
				// 组装 LQR 控制上下文(目标值/限幅/状态)，并执行一次 LQR 解算
				// 组装 LQR 控制上下文(目标值/限幅/状态)，并执行一次 LQR 解算
				chassis_lqr_context_t lqr_ctx = {
                    .gimbal = &TwoBoardControlGimbal, .supercap = &SuperCap,
                    .x_set = x_set, .dx_set = dx_set,
                    .wheel_dx_limit = OutPowerWheelDx, .joint_dx_limit = OutPowerJointDx,
                    .pitch_balance = pitchToBadyBalance, .confidence = confidence,
                    .liftoff_detected = liftoff_detected
                };
                chassis_control_set_owner(CHASSIS_OWNER_LQR);
                chassis_lqr_step(&chassis_move, &lqr_ctx);
                pitchToBadyBalance = lqr_ctx.pitch_balance;
                confidence = lqr_ctx.confidence;
                liftoff_detected = lqr_ctx.liftoff_detected;
				
				//正常站立后突然倒地，单箭头状态转换为无力，防止机体发散一直冲的保护
				if(fabs(INS_data.angle_pitch)>1.6f||chassis_move.Left_Leg.leg_phi0<0.4f||chassis_move.Left_Leg.leg_phi0>2.8f||chassis_move.Right_Leg.leg_phi0<0.4f||chassis_move.Right_Leg.leg_phi0>2.8f)
				{
					chassis_move.chassis_state=ZERO_FORCE;
				}
				//掉线保护
				if(toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE) || toe_is_error(CHASSIS_MOTOR3_TOE) || toe_is_error(CHASSIS_MOTOR4_TOE) || toe_is_error(CHASSIS_MOTOR5_TOE) || toe_is_error(CHASSIS_MOTOR6_TOE))
				{
					chassis_move.chassis_state=ZERO_FORCE;
				}		
				
				// 冲击/打滑检测：用滤波速度与轮速之差判断是否撞台阶，输出碰撞置信度
				// 冲击/打滑检测：用滤波速度与轮速之差判断是否撞台阶，输出碰撞置信度
				impact_detector_update(chassis_move.Leg_State.kf_dx,chassis_move.Leg_State.wheel_dx,(chassis_move.Leg_State.kf_dx-chassis_move.Leg_State.wheel_dx),chassis_move.Leg_State.wheel_dx_Gap);
				chassis_move.ClimbFlag=impact_get_confidence();

///////////////////KNN检测上台阶///////////////////////////////////////////////////////
//自己调的参数不好，轮毂的R给太大，轮腿退化成小板凳（theta和pitch的K大小近似）				
//导致自己不适用腿倾角过大的方案
//但是速度差检测方案面对小弹丸打滑又由点无力，而且150mm和200mm的阈值不能共用
//所以自己用上了KNN检测，但是实际效果也并非特别好，也容易误判，自己连夜打补丁勉强实现效果（真是绕了好大一圈）
//我这个KNN判断适用于进距离伸腿进入该模式然后上台阶，远一点就容易误判（也是受限于时间，也许多采集远距离上台阶的数据就好）
//但是我近距离是考虑到远距离可能中间有小弹丸，但是新规则小弹丸少了，而且官方场地会自己清理小弹丸了，也许直接速度差就够用了QAQ
				// 腿长足够(已伸腿)时累计计数，作为进入上台阶状态的延时门槛
				// 腿长足够(已伸腿)时累计计数，作为进入上台阶状态的延时门槛
				if(Leg_L>=0.29f)
				{
				chassis_move.ClimbTime++;
					if(chassis_move.ClimbTime>=400)
					{
					chassis_move.ClimbTime=400;
					}
				}
				else
				{
				chassis_move.ClimbTime=0;
				}
					
				//蹭台阶时转换阈值
				if(chassis_move.ClimbTheStairsFlag==1&&impact_is_detected()&&chassis_move.ClimbTime==400&&chassis_move.vx_set>=0.2f)//&&(chassis_move.Leg_State.kf_dx-chassis_move.Leg_State.wheel_dx)<=-1.5f&&(chassis_move.Leg_State.kf_dx)>1.3f&&TwoBoardControlGimbal.legL_mode==3)//&&(chassis_move.Left_Leg.leg_phi0>2.0f&&chassis_move.Right_Leg.leg_phi0>2.0))
				{
					//chassis_move.ClimbFlag=1;
					chassis_move.chassis_state=CLIMB_THE_STAIRS;
				}
/////////////////////////////////////////////////////////////////////////////////////
				break;
			}
			case ZERO_FORCE:
			{
				chassis_stay_ZERO_FORCE();
				
				//这个if使得我死后复活无法直接进入不了下一个状态，除非换模式，使得遥控器换模式可以复活，或者按z键复活
				if (chassis_move.last_chassis_mode == CHASSIS_ZERO_FORCE)
				{
						//强行保证复位后时电机使能
					while(
					chassis_move.Joint_Left_Ahead.chassis_motor_measure->Status!=1||
					chassis_move.Joint_Left_Back.chassis_motor_measure->Status!=1||
					chassis_move.Joint_Right_Ahead.chassis_motor_measure->Status!=1||
					chassis_move.Joint_Right_Back.chassis_motor_measure->Status!=1)
					{
						//关节电机初始化
                        if (chassis_input_current() != chassis_selected_source) {
                            chassis_clear_leg_outputs();
                            return;
                        }
						Joint_motor_Init();
						vTaskDelay(CHASSIS_CONTROL_TIME_MS);
					}
					chassis_move.chassis_state=FALLING_DOWN;
					//身体朝上腿正常范围可直接准备起立
						if(fabs(INS_data.angle_pitch)<0.8f&&chassis_move.Right_Leg.leg_phi0<3.0f&&chassis_move.Right_Leg.leg_phi0>0.7f&&chassis_move.Left_Leg.leg_phi0<3.0f&&chassis_move.Left_Leg.leg_phi0>0.7f)
						{
							chassis_move.chassis_state=FALLING_TO_STANDING;
						}
				}
				break;
			}
			case FALLING_DOWN:
			{
				//这里原本想起立前头摆正前或正后，但是有点设计问题，旋转头和腿时会有概率卡死，所以变成了头无力旋转腿
				if(1)//(fabs(TwoBoardControlGimbal.relative_angle_yaw)<0.2f||fabs(TwoBoardControlGimbal.relative_angle_yaw)>2.9f)
				{
						//自救时腿伸长
						chassis_move.Right_Leg.leg_L_set=0.30f;
						chassis_move.Left_Leg.leg_L_set=0.30f;
						//通过设置phi角实现旋转腿，每次set越大转的越快
						chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0-0.3f;
						chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0-0.3f;
							//某个特殊的倒地自救腿需要换个方向
							if(INS_data.angle_pitch<-1.0f)
							{
								chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0+0.3f;
								chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0+0.3f;
							}
						//腿旋转到可起立状态就不转了
						if((chassis_move.Leg_State.left_theta<1.4f&&0.5f<chassis_move.Leg_State.left_theta)&&fabs(INS_data.angle_pitch)<0.8f)//((fabs(1.4f-chassis_move.Leg_State.left_theta)<0.1f&&fabs(INS_data.angle_pitch)<0.8f))
						{
							chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0;
						}
						if((chassis_move.Leg_State.right_theta<1.4f&&0.5f<chassis_move.Leg_State.right_theta)&&fabs(INS_data.angle_pitch)<0.8f)						//if(fabs(1.4f-chassis_move.Leg_State.right_theta)<0.1f&&fabs(INS_data.angle_pitch)<0.8f)
						{
							chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0;
						}
						//当两个腿差太大时，可能会导致起不来，一直游泳，所以需要变个差速
						if((fabs(chassis_move.Leg_State.left_theta-chassis_move.Leg_State.right_theta)>0.8)&&fabs(INS_data.angle_pitch)>0.3f)
						{
							if(INS_data.angle_pitch<-1.0f)
							{
							chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0+0.3f;
							chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0+0.6f;
							}
							else
							{
							chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0-0.3f;
							chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0-0.6f;
							}
						}
						
						chassis_control_set_owner(CHASSIS_OWNER_POSITION);
						chassis_stay_FAILING();
				}
					//当腿进入目标可起立状态则切换状态
						if((chassis_move.Leg_State.left_theta<1.4f&&0.5f<chassis_move.Leg_State.left_theta)&&(chassis_move.Leg_State.right_theta<1.4f&&0.5f<chassis_move.Leg_State.right_theta)&&fabs(INS_data.angle_pitch)<0.3f)					//if((fabs(1.4f-chassis_move.Leg_State.left_theta)<0.1f)&&(fabs(1.4f-chassis_move.Leg_State.right_theta)<0.1f)&&fabs(INS_data.angle_pitch)<0.3)
					{
						chassis_move.chassis_state=FALLING_TO_STANDING;
					}
				break;
			}
			case FALLING_TO_ONE_STANDING:
			{		
				chassis_move.Left_Leg.leg_L_set=0.12;
				chassis_move.Right_Leg.leg_L_set=0.12;
				chassis_move.L_set=0.12;
				chassis_move.Left_Leg.leg_phi0_set=1.57;
				chassis_move.Right_Leg.leg_phi0_set=1.57;
				chassis_control_set_owner(CHASSIS_OWNER_POSITION);
				chassis_stay_FAILING();
				
				// 第一阶段完成后，切换到左右腿各自的第二阶段目标。
				if((fabs(chassis_move.Left_Leg.leg_phi0_set-chassis_move.Left_Leg.leg_phi0)<1.1f)&&
				   (fabs(chassis_move.Right_Leg.leg_phi0_set-chassis_move.Right_Leg.leg_phi0)<1.1f))
				{
					chassis_move.chassis_state=FALLING_TO_TWO_STANDING;
				}
				break;
			}
			case FALLING_TO_TWO_STANDING:
			{
				chassis_move.Left_Leg.leg_L_set = 0.12f;
				chassis_move.Right_Leg.leg_L_set = 0.12f;
				chassis_move.L_set = 0.12f;
				chassis_move.Left_Leg.leg_phi0_set = -0.78f;
				chassis_move.Right_Leg.leg_phi0_set = 0.78f;
				chassis_control_set_owner(CHASSIS_OWNER_POSITION);
				chassis_stay_FAILING();
				if (fabs(chassis_move.Left_Leg.leg_phi0_set - chassis_move.Left_Leg.leg_phi0) < 1.1f &&
				    fabs(chassis_move.Right_Leg.leg_phi0_set - chassis_move.Right_Leg.leg_phi0) < 1.1f) {
					chassis_move.chassis_state = STANDING;
					chassis_move.ClimbTheStairsFlag = 0;
					chassis_move.skip_ClimbTheStairsFlag = 0;
				}
				break;
			}
			case PID_CONTROL_LEG_AND_WHEEL://小板凳模式，调好后其实不怎么用的到，验证算法、参数、debug'时可能会再用到
			{		
				chassis_control_set_owner(CHASSIS_OWNER_POSITION);
                chassis_stay_PID_CONTROL_LEG_AND_WHEEL();
				break;
			}
			case CLIMB_THE_STAIRS://上台阶的状态
			{
				chassis_control_set_owner(CHASSIS_OWNER_POSITION);
                chassis_stay_CLIMB_THE_STAIRS();
				break;
			}
			default:
				chassis_stay_ZERO_FORCE();
				break;
		}
	}
	else
	{
		// 非跟随云台/陀螺模式时，仅按位置控制维持倒地(FAILING)状态
		chassis_control_set_owner(CHASSIS_OWNER_POSITION);
		chassis_stay_FAILING();
	}
}



static void chassis_speed_calc(void)
{
    /* Both modes use body-forward linear acceleration, never navigation X/Y. */
    chassis_move.Leg_State.dd_x = INS_data.ax;
    if (chassis_move.chassis_mode == CHASSIS_FOOT_HOLD) {
        /* Forward is left negative/right positive. LR wy is nose-up, hence
         * the axle's right-hand pitch rate added to wheel speed is -wy. */
        float left = chassis_move.Wheel_Left.chassis_motor_measure->speed_rads;
        float right = chassis_move.Wheel_Right.chassis_motor_measure->speed_rads;
        chassis_move.Leg_State.wheel_dx = 0.5f * (right - left) * WheelRadius;
        chassis_move.Leg_State.d_x_raw = chassis_move.Leg_State.wheel_dx - INS_data.wy * WheelRadius;
        return;
    }
    static float left_wheel_w,right_wheel_w;
	static float left_body_dx,right_body_dx;
	//最后要的dx是平动的速度，不能直接用编码器值，具体为何解算看论文
		left_wheel_w=chassis_move.Wheel_Left.chassis_motor_measure->speed_rads+INS_data.wy-chassis_move.Left_Leg.leg_d_phi0;//沿y轴正方向，四指方向为减小的方向
		right_wheel_w=-chassis_move.Wheel_Right.chassis_motor_measure->speed_rads+INS_data.wy-chassis_move.Right_Leg.leg_d_phi0;//沿y轴正方向，四指方向为减小的方向
		chassis_move.Leg_State.wheel_dx=(-left_wheel_w-right_wheel_w)*WheelRadius;
		chassis_move.Leg_State.wheel_dx_Gap=(left_wheel_w-right_wheel_w)*WheelRadius;
		left_body_dx=-left_wheel_w*WheelRadius+chassis_move.Left_Leg.leg_L*chassis_move.Leg_State.d_theta*arm_cos_f32(chassis_move.Leg_State.left_theta)+chassis_move.Left_Leg.leg_d_L*arm_sin_f32(chassis_move.Leg_State.left_theta);
		right_body_dx=-right_wheel_w*WheelRadius+chassis_move.Right_Leg.leg_L*chassis_move.Leg_State.d_theta*arm_cos_f32(chassis_move.Leg_State.right_theta)+chassis_move.Right_Leg.leg_d_L*arm_sin_f32(chassis_move.Leg_State.right_theta);
		chassis_move.Leg_State.d_x_raw=(right_body_dx+left_body_dx)/2;
}

static void chassis_Fn_calc(void)
{
	if (!chassis_move.Left_Leg.model_valid
		|| !chassis_move.Right_Leg.model_valid
		|| chassis_move.Left_Leg.leg_L < 1.0e-6
		|| chassis_move.Right_Leg.leg_L < 1.0e-6) {
		chassis_move.Left_Leg.Fn = 0.0f;
		chassis_move.Right_Leg.Fn = 0.0f;
		return;
	}
	//离地检测的支持力计算，具体看玺佬论文
	chassis_move.Right_Leg.leg_dd_L=0.19f*((chassis_move.Right_Leg.leg_d_L-chassis_move.Right_Leg.leg_d_L_last)/0.001f)+0.81f*chassis_move.Right_Leg.leg_dd_L;
	chassis_move.Left_Leg.leg_dd_L=0.19f*((chassis_move.Left_Leg.leg_d_L-chassis_move.Left_Leg.leg_d_L_last)/0.001f)+0.81f*chassis_move.Left_Leg.leg_dd_L;
	chassis_move.Leg_State.right_dd_theta=0.19f*((chassis_move.Leg_State.d_theta - chassis_move.Leg_State.right_d_theta_last)/0.001f)+0.81f*chassis_move.Leg_State.right_dd_theta;
	chassis_move.Leg_State.left_dd_theta=0.19f*((chassis_move.Leg_State.d_theta - chassis_move.Leg_State.left_d_theta_last)/0.001f)+0.81f*chassis_move.Leg_State.left_dd_theta;

	float P_R,P_L;
	P_R=-chassis_move.Right_Leg.F*arm_cos_f32(chassis_move.Leg_State.right_theta)+chassis_move.Right_Leg.Tp*arm_sin_f32(chassis_move.Leg_State.right_theta)/chassis_move.Right_Leg.leg_L;
	chassis_move.Right_Leg.Fn=P_R+1.54f*9.76f+1.54f*
	(
	INS_data.az-
	chassis_move.Right_Leg.leg_dd_L*arm_cos_f32(chassis_move.Leg_State.right_theta)+
	2*chassis_move.Right_Leg.leg_d_L*chassis_move.Leg_State.right_d_theta*arm_sin_f32(chassis_move.Leg_State.right_theta)+
	chassis_move.Right_Leg.leg_L*chassis_move.Leg_State.right_dd_theta*arm_sin_f32(chassis_move.Leg_State.right_theta)+
	chassis_move.Right_Leg.leg_L*chassis_move.Leg_State.right_d_theta*chassis_move.Leg_State.right_d_theta*arm_cos_f32(chassis_move.Leg_State.right_theta)
	);//注意：这里的Fn是地面对轮子的支持力，所以不应该加上气弹簧的竖值分量。但是可能是我忽略气弹簧带来的Tp，所以Fn算的较小（30、0），所以FnMax变成了-20
	
	P_L=-chassis_move.Left_Leg.F*arm_cos_f32(chassis_move.Leg_State.left_theta)+chassis_move.Left_Leg.Tp*arm_sin_f32(chassis_move.Leg_State.left_theta)/chassis_move.Left_Leg.leg_L;
	chassis_move.Left_Leg.Fn=P_L+1.54f*9.76f+1.54f*
	(
	INS_data.az-
	chassis_move.Left_Leg.leg_dd_L*arm_cos_f32(chassis_move.Leg_State.left_theta)+
	2*chassis_move.Left_Leg.leg_d_L*chassis_move.Leg_State.left_d_theta*arm_sin_f32(chassis_move.Leg_State.left_theta)+
	chassis_move.Left_Leg.leg_L*chassis_move.Leg_State.left_dd_theta*arm_sin_f32(chassis_move.Leg_State.left_theta)+
	chassis_move.Left_Leg.leg_L*chassis_move.Leg_State.left_d_theta*chassis_move.Leg_State.left_d_theta*arm_cos_f32(chassis_move.Leg_State.left_theta)
	);
	
	chassis_move.Right_Leg.leg_d_L_last=chassis_move.Right_Leg.leg_d_L;
	chassis_move.Leg_State.right_d_theta_last=chassis_move.Leg_State.d_theta;
	chassis_move.Left_Leg.leg_d_L_last=chassis_move.Left_Leg.leg_d_L;
	chassis_move.Leg_State.left_d_theta_last=chassis_move.Leg_State.d_theta;
}

static void chassis_stay_PID_CONTROL_LEG_AND_WHEEL(void)
{
		//底盘phi范围太小，倒地启动时加入x、dx会发散，也为之后加入腿部启动做准备
		chassis_move.Wheel_Left.Tp=	
		(0
//		+chassis_move.Left_Leg.K[0]*(chassis_move.Leg_State.theta)			
//		+chassis_move.Left_Leg.K[2]*(chassis_move.Leg_State.d_theta)
		-chassis_move.Right_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)		
		-chassis_move.Right_Leg.K[6]*(dx_set-chassis_move.Leg_State.kf_dx)//limit_symmetric((dx_set-chassis_move.Leg_State.kf_dx),0.2)			
		+chassis_move.Left_Leg.K[8]*(chassis_move.Leg_State.phi)		
		+chassis_move.Left_Leg.K[10]*(chassis_move.Leg_State.d_phi)
		)
		;
		//扭矩赋值
		chassis_move.Wheel_Left.Tp=limit_symmetric(chassis_move.Wheel_Left.Tp,Maxout_3508);
		chassis_move.Wheel_Right.Tp=-chassis_move.Wheel_Left.Tp;
		chassis_move.Wheel_Left.set_current=(chassis_move.Wheel_Left.Tp-chassis_move.Yaw_turn/2)*LR_WHEEL_CURRENT_PER_NM;
		chassis_move.Wheel_Right.set_current=(chassis_move.Wheel_Right.Tp-chassis_move.Yaw_turn/2)*LR_WHEEL_CURRENT_PER_NM;
		
			chassis_move.Left_Leg.leg_L_set=CHASSIS_LEG_MIN;
			chassis_move.Right_Leg.leg_L_set=CHASSIS_LEG_MIN;
			chassis_move.L_set=CHASSIS_LEG_MIN;
			chassis_move.Left_Leg.leg_phi0_set=1.57;
			chassis_move.Right_Leg.leg_phi0_set=1.57;
			//逆解腿部，用于起立
			if (!chassis_prepare_leg_position_control()) {
				chassis_clear_leg_outputs();
				return;
			}
			gimbal_PID_calc(&chassis_move.Joint_Right_Ahead.JointAngle,chassis_move.Right_Leg.hip_q2,chassis_move.Right_Leg.hip_q2_set);
			PID_calc(&chassis_move.Joint_Right_Ahead.JointSpeed,chassis_move.Right_Leg.hip_d_q2,chassis_move.Joint_Right_Ahead.JointAngle.out);
			chassis_move.Joint_Right_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Right_Leg.model, 0U, chassis_move.Joint_Right_Ahead.JointSpeed.out);
			
			gimbal_PID_calc(&chassis_move.Joint_Right_Back.JointAngle,chassis_move.Right_Leg.hip_q1,chassis_move.Right_Leg.hip_q1_set);
			PID_calc(&chassis_move.Joint_Right_Back.JointSpeed,chassis_move.Right_Leg.hip_d_q1,chassis_move.Joint_Right_Back.JointAngle.out);
			chassis_move.Joint_Right_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Right_Leg.model, 1U, chassis_move.Joint_Right_Back.JointSpeed.out);

			gimbal_PID_calc(&chassis_move.Joint_Left_Ahead.JointAngle,chassis_move.Left_Leg.hip_q2,chassis_move.Left_Leg.hip_q2_set);
			PID_calc(&chassis_move.Joint_Left_Ahead.JointSpeed,chassis_move.Joint_Left_Ahead.chassis_motor_measure->Speed,chassis_move.Joint_Left_Ahead.JointAngle.out);
			chassis_move.Joint_Left_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 1U, chassis_move.Joint_Left_Ahead.JointSpeed.out);
			
			gimbal_PID_calc(&chassis_move.Joint_Left_Back.JointAngle,chassis_move.Left_Leg.hip_q1,chassis_move.Left_Leg.hip_q1_set);
			PID_calc(&chassis_move.Joint_Left_Back.JointSpeed,chassis_move.Joint_Left_Back.chassis_motor_measure->Speed,chassis_move.Joint_Left_Back.JointAngle.out);
			chassis_move.Joint_Left_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 0U, chassis_move.Joint_Left_Back.JointSpeed.out);

}

static void chassis_recovery_joint_control(joint_motor_t *joint,
                                           const rm26_leg_model_t *model,
                                           uint8_t channel, float position,
                                           float speed, float target)
{
    gimbal_PID_calc(&joint->JointAngle, position, target);
    PID_calc(&joint->JointSpeed, speed, joint->JointAngle.out);
    joint->set_Tp = rm26_leg_torque_command(model, channel, joint->JointSpeed.out);
}

static void chassis_stay_FAILING(void)
{
    if (!chassis_prepare_leg_position_control()) {
        chassis_clear_leg_outputs();
        return;
    }
    chassis_move.Wheel_Left.set_current = 0;
    chassis_move.Wheel_Right.set_current = 0;
    chassis_recovery_joint_control(&chassis_move.Joint_Right_Ahead, &chassis_move.Right_Leg.model,
        0U, chassis_move.Right_Leg.hip_q2, chassis_move.Right_Leg.hip_d_q2,
        chassis_move.Right_Leg.hip_q2_set);
    chassis_recovery_joint_control(&chassis_move.Joint_Right_Back, &chassis_move.Right_Leg.model,
        1U, chassis_move.Right_Leg.hip_q1, chassis_move.Right_Leg.hip_d_q1,
        chassis_move.Right_Leg.hip_q1_set);
    chassis_recovery_joint_control(&chassis_move.Joint_Left_Ahead, &chassis_move.Left_Leg.model,
        1U, chassis_move.Left_Leg.hip_q2, chassis_move.Joint_Left_Ahead.chassis_motor_measure->Speed,
        chassis_move.Left_Leg.hip_q2_set);
    chassis_recovery_joint_control(&chassis_move.Joint_Left_Back, &chassis_move.Left_Leg.model,
        0U, chassis_move.Left_Leg.hip_q1, chassis_move.Joint_Left_Back.chassis_motor_measure->Speed,
        chassis_move.Left_Leg.hip_q1_set);
}

static void chassis_stay_ZERO_FORCE(void)
{
		chassis_move.Wheel_Left.set_current=0;
		chassis_move.Wheel_Right.set_current=0;
		chassis_move.Joint_Right_Ahead.set_Tp=0;
		chassis_move.Joint_Right_Back.set_Tp=0;
		chassis_move.Joint_Left_Ahead.set_Tp=0;
		chassis_move.Joint_Left_Back.set_Tp=0;
}

static void chassis_jump_set(void)
{
	//用elseif的状态机
	if(chassis_move.chassis_jump_stage==SQUAT_DOWN)//收腿
	{
		chassis_move.JumpFlyFlag=0;
		PID_init(&chassis_move.Right_Leg.L_PID,3000,0,200,JOINT_CURRENT_I_BAND,JOINT_CURRENT_DT,JOINT_CURRENT_MAX_OUT,JOINT_CURRENT_MAX_IOUT);
		PID_init(&chassis_move.Left_Leg.L_PID,3000,0,200,JOINT_CURRENT_I_BAND,JOINT_CURRENT_DT,JOINT_CURRENT_MAX_OUT,JOINT_CURRENT_MAX_IOUT);
		chassis_move.L_set=0.15f;
		chassis_move.Left_Leg.leg_L_set=0.15f;
		chassis_move.Right_Leg.leg_L_set=0.15f;
		chassis_move.JumpF=-200.0f;
		chassis_move.chassis_jump_stage=EXTENDING_LEGS;
	}
	//伸腿
	else if(chassis_move.chassis_jump_stage==EXTENDING_LEGS&&(chassis_move.Left_Leg.leg_L<=0.16f)&&(chassis_move.Right_Leg.leg_L<=0.16f))//&&(fabs(chassis_move.Leg_State.theta)<0.1f))
	{
		chassis_move.JumpFlyFlag=1;
		chassis_move.L_set=0.4f;
		chassis_move.Left_Leg.leg_L_set=0.4f;
		chassis_move.Right_Leg.leg_L_set=0.4f;
		chassis_move.JumpF=0.0f;//200.0f;
		chassis_move.chassis_jump_stage=CONTRACTING_LEGS;
	}
	//空中收腿
	else if(chassis_move.chassis_jump_stage==CONTRACTING_LEGS&&(chassis_move.Left_Leg.leg_L>=0.30f)&&(chassis_move.Right_Leg.leg_L>=0.30f))//&&(fabs(chassis_move.Leg_State.theta)<0.1f))
	{
		chassis_move.JumpFlyFlag=1;
		chassis_move.L_set=0.15f;
		chassis_move.Left_Leg.leg_L_set=0.1f;
		chassis_move.Right_Leg.leg_L_set=0.1f;
		chassis_move.JumpF=-200.0f;//0
		chassis_move.chassis_jump_stage=SOFT_LANDING;
	}
	//为落地准备伸腿
	else if(chassis_move.chassis_jump_stage==SOFT_LANDING&&(chassis_move.Left_Leg.leg_L<=0.18f)&&(chassis_move.Right_Leg.leg_L<=0.18f))
	{
		chassis_move.JumpFlyTime++;
		chassis_move.JumpFlyFlag=1;
		chassis_move.L_set=0.24f;
		chassis_move.Left_Leg.leg_L_set=0.18f;
		chassis_move.Right_Leg.leg_L_set=0.18f;
		chassis_move.JumpF=-200.0f;//0
		if(chassis_move.JumpFlyTime>=220)
		{
		chassis_move.chassis_jump_stage=RETURN_TO_READY;
		}
	}
	//为落地准备收腿
	else if(chassis_move.chassis_jump_stage==RETURN_TO_READY)//&&(chassis_move.Left_Leg.leg_L>=0.24f)&&(chassis_move.Right_Leg.leg_L>=0.24f))//&&(chassis_move.Left_Leg.Fn>FnMax)&&(chassis_move.Right_Leg.Fn>FnMax)
	{
		chassis_move.JumpFlyTime=0;
		chassis_move.JumpFlyFlag=1;
		chassis_move.L_set=0.24f;
		chassis_move.Left_Leg.leg_L_set=0.18f;
		chassis_move.Right_Leg.leg_L_set=0.18f;
		chassis_move.JumpF=60.0f;
		chassis_move.chassis_jump_stage=READY_TO_JUMP;
	}
	//为下次跳跃做准备，防止继续联调
	else if(chassis_move.chassis_jump_stage==READY_TO_JUMP)
	{
		chassis_move.JumpFlyFlag=0;
		chassis_move.L_set=0.24f;
		chassis_move.Left_Leg.leg_L_set=0.18f;
		chassis_move.Right_Leg.leg_L_set=0.18f;
		chassis_move.JumpF=60.0f;
	}
	
}

static void chassis_get_F(void)
{
	//跳的时候有新的F和腿长PID不一样，所以有个选择
	if(chassis_move.JumpFlag==1)
	{
		chassis_jump_set();
	}
	else
	{
		chassis_move.JumpFlyFlag=0;
		chassis_move.JumpF=0;
		chassis_move.chassis_jump_stage=SQUAT_DOWN;
		if(chassis_move.Right_Leg.L_PID.Ki!=JOINT_CURRENT_KI)
		{
		PID_init(&chassis_move.Right_Leg.L_PID,JOINT_CURRENT_KP,JOINT_CURRENT_KI,JOINT_CURRENT_KD,JOINT_CURRENT_I_BAND,JOINT_CURRENT_DT,JOINT_CURRENT_MAX_OUT,JOINT_CURRENT_MAX_IOUT);
		PID_init(&chassis_move.Left_Leg.L_PID,JOINT_CURRENT_KP,JOINT_CURRENT_KI,JOINT_CURRENT_KD,JOINT_CURRENT_I_BAND,JOINT_CURRENT_DT,JOINT_CURRENT_MAX_OUT,JOINT_CURRENT_MAX_IOUT);
		}
	}
	/*设定腿的F，包括跳跃力，roll轴补偿力，前馈力，设定L的PID力*/
	
				//roll轴补偿力计算，简单直接套了一个PD	
				stab_roll_F=(chassis_move.roll_set-INS_data.angle_roll)*StabRollForceKP-INS_data.wx*StabRollForceKD;
				//roll轴补偿力限幅
				if(stab_roll_F>StabRollForceMAX) 
				{
				stab_roll_F=StabRollForceMAX;
				}
				else if(stab_roll_F<-StabRollForceMAX) 
				{
				stab_roll_F=-StabRollForceMAX;
				}
				
		Forward_F_Right=ForwardForceRight;
		Forward_F_Left=ForwardForceRight;

	Leg_L=(chassis_move.Left_Leg.leg_L+chassis_move.Right_Leg.leg_L)/2;
						
			//南方科技大学24轮腿开源报告的离心力补偿方案，用于解决高速运动转向时离心力太大导致的翻车。
			FnForFa=1.5*(24*(2*Leg_L+0.5f)/8/0.5f/0.5f*fabs(pow(chassis_move.Wheel_Right.chassis_motor_measure->speed_rads*0.065f,2)-pow(chassis_move.Wheel_Left.chassis_motor_measure->speed_rads*0.065f,2)));
			if(fabs(chassis_move.Wheel_Right.chassis_motor_measure->speed_rads)>fabs(chassis_move.Wheel_Left.chassis_motor_measure->speed_rads))
			{
				RightFnForFa=FnForFa;
				LeftFnForFa=-FnForFa;
			}
			else if(fabs(chassis_move.Wheel_Right.chassis_motor_measure->speed_rads)<fabs(chassis_move.Wheel_Left.chassis_motor_measure->speed_rads))
			{
				LeftFnForFa=FnForFa;
				RightFnForFa=-FnForFa;
			}

		// 串联二连杆机构无原五连杆气弹簧补偿；若加装气弹簧需按新机构重新建模
		LeftGasSpringForceForV=0;
		RightGasSpringForceForV=0;
			
		//暂时通过设定腿长然后KP设定F,-是上提，正是下拉
	chassis_move.Right_Leg.F=-LeftGasSpringForceForV-Forward_F_Right-PID_calc(&chassis_move.Right_Leg.L_PID,chassis_move.Right_Leg.leg_L,chassis_move.Right_Leg.leg_L_set)-chassis_move.JumpF-RightFnForFa-stab_roll_F;
	chassis_move.Left_Leg.F=-RightGasSpringForceForV-Forward_F_Left-PID_calc(&chassis_move.Left_Leg.L_PID,chassis_move.Left_Leg.leg_L,chassis_move.Left_Leg.leg_L_set)-chassis_move.JumpF-LeftFnForFa+stab_roll_F;
			
}

static void chassis_stay_CLIMB_THE_STAIRS(void)
{
				//蹭台阶状态机
				switch(chassis_move.chassis_climb_stage)
				{
					case FALL_DOWN://身体刚倒下，腿定死
					{
						//这个状态应该是进入之后立马切换，是之前腿长时可直接通过倾角上台阶的方式
						chassis_move.ChassisClimbFallDownTime++;
						//腿身长摆正的控制量
						chassis_move.Left_Leg.leg_phi0_set=1.57;
						chassis_move.Right_Leg.leg_phi0_set=1.57;
						chassis_move.Right_Leg.leg_L_set=0.35f;
						chassis_move.Left_Leg.leg_L_set=0.35f;
										if(TwoBoardControlGimbal.legL_mode==3)//只要是伸着腿就可以进下一阶段，因为这个状态的逻辑判断已经放在STANDING
										{
											chassis_move.chassis_climb_stage=LEGS_TURN;
										}
									if(((chassis_move.ChassisClimbFallDownTime)>=20))//键鼠控制时的一个小bug的补充
									{
										chassis_move.ChassisClimbFallDownTime=0;
										chassis_move.chassis_state=STANDING;
									}
							break;
					}
					case LEGS_TURN://旋转腿
					{
						chassis_move.ChassisClimbFallDownTime++;
						chassis_move.Right_Leg.leg_L_set=0.35f;
						chassis_move.Left_Leg.leg_L_set=0.35f;
						chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0+0.5f;//改大小控制旋转速度
						chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0+0.5f;
						if((fabs(1.4f-chassis_move.Leg_State.left_theta)<0.1f))//旋转到大概的角度就停下
						{
							chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0;
						}
						if(fabs(1.4f-chassis_move.Leg_State.right_theta)<0.1f)
						{
							chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0;
						}
										//两条腿都转到目标位置然后准备收腿
										if((fabs(1.4f-chassis_move.Leg_State.left_theta)<0.1f)&&(fabs(1.4f-chassis_move.Leg_State.right_theta)<0.1f))
										{
											chassis_move.chassis_climb_stage=LEGS_SHORT;
										}
							break;
					}
					case LEGS_SHORT://收腿
					{
						//腿长变短，腿倾角不变
						chassis_move.Right_Leg.leg_L_set=0.11f;
						chassis_move.Left_Leg.leg_L_set=0.11f;
						chassis_move.Left_Leg.leg_phi0_set=chassis_move.Left_Leg.leg_phi0;
						chassis_move.Right_Leg.leg_phi0_set=chassis_move.Right_Leg.leg_phi0;
										if(chassis_move.Right_Leg.leg_L<0.2&&chassis_move.Left_Leg.leg_L<0.2)//收完腿就可以起立了
										{
											chassis_move.chassis_state=FALLING_TO_STANDING;
										}
							break;
					}
			default:
				chassis_move.chassis_state=ZERO_FORCE;
				break;
				}

			chassis_move.Wheel_Left.set_current=0;
			chassis_move.Wheel_Right.set_current=0;
			//逆解腿部，用于起立
			if (!chassis_prepare_leg_position_control()) {
				chassis_clear_leg_outputs();
				return;
			}
			gimbal_PID_calc(&chassis_move.Joint_Right_Ahead.JointAngle,chassis_move.Right_Leg.hip_q2,chassis_move.Right_Leg.hip_q2_set);
			PID_calc(&chassis_move.Joint_Right_Ahead.JointSpeed,chassis_move.Right_Leg.hip_d_q2,chassis_move.Joint_Right_Ahead.JointAngle.out);
			chassis_move.Joint_Right_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Right_Leg.model, 0U, chassis_move.Joint_Right_Ahead.JointSpeed.out);
			
			gimbal_PID_calc(&chassis_move.Joint_Right_Back.JointAngle,chassis_move.Right_Leg.hip_q1,chassis_move.Right_Leg.hip_q1_set);
			PID_calc(&chassis_move.Joint_Right_Back.JointSpeed,chassis_move.Right_Leg.hip_d_q1,chassis_move.Joint_Right_Back.JointAngle.out);
			chassis_move.Joint_Right_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Right_Leg.model, 1U, chassis_move.Joint_Right_Back.JointSpeed.out);

			gimbal_PID_calc(&chassis_move.Joint_Left_Ahead.JointAngle,chassis_move.Left_Leg.hip_q2,chassis_move.Left_Leg.hip_q2_set);
			PID_calc(&chassis_move.Joint_Left_Ahead.JointSpeed,chassis_move.Joint_Left_Ahead.chassis_motor_measure->Speed,chassis_move.Joint_Left_Ahead.JointAngle.out);
			chassis_move.Joint_Left_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 1U, chassis_move.Joint_Left_Ahead.JointSpeed.out);
			
			gimbal_PID_calc(&chassis_move.Joint_Left_Back.JointAngle,chassis_move.Left_Leg.hip_q1,chassis_move.Left_Leg.hip_q1_set);
			PID_calc(&chassis_move.Joint_Left_Back.JointSpeed,chassis_move.Joint_Left_Back.chassis_motor_measure->Speed,chassis_move.Joint_Left_Back.JointAngle.out);
			chassis_move.Joint_Left_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 0U, chassis_move.Joint_Left_Back.JointSpeed.out);
}
