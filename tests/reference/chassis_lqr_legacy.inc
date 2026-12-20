static void chassis_stay_STANDING(void)
{
	 //不同的腿长情况给不同的补充，实现一个比较好的原地站立效果
		if(TwoBoardControlGimbal.legL_mode==3)
		{
		pitchToBadyBalance=0.13;
		}
		else if(TwoBoardControlGimbal.legL_mode==1)
		{
		pitchToBadyBalance=0.17;
		}
		else
		{
		pitchToBadyBalance=0.20;
		}
		
		chassis_move.Wheel_Left.Tp=	
		(0
		+chassis_move.Left_Leg.K[0]*(chassis_move.Leg_State.theta-pitchToBadyBalance)		
		+chassis_move.Left_Leg.K[2]*chassis_move.Leg_State.d_theta		
		-chassis_move.Left_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)				
		-chassis_move.Left_Leg.K[6]*limit_symmetric((dx_set-chassis_move.Leg_State.kf_dx),OutPowerWheelDx)				
		+chassis_move.Left_Leg.K[8]*(chassis_move.Leg_State.phi)		
		+chassis_move.Left_Leg.K[10]*(chassis_move.Leg_State.d_phi)
		);
		chassis_move.Wheel_Right.Tp=	
		-(0
		+chassis_move.Right_Leg.K[0]*(chassis_move.Leg_State.theta-pitchToBadyBalance)			
		+chassis_move.Right_Leg.K[2]*chassis_move.Leg_State.d_theta	
		-chassis_move.Right_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)				
		-chassis_move.Right_Leg.K[6]*limit_symmetric((dx_set-chassis_move.Leg_State.kf_dx),OutPowerWheelDx)					
		+chassis_move.Right_Leg.K[8]*(chassis_move.Leg_State.phi)		
		+chassis_move.Right_Leg.K[10]*(chassis_move.Leg_State.d_phi)			
		);
		chassis_move.Left_Leg.Tp=
		-(0
		+chassis_move.Left_Leg.K[1]*(chassis_move.Leg_State.theta-pitchToBadyBalance)	
		+chassis_move.Left_Leg.K[3]*chassis_move.Leg_State.d_theta
		-chassis_move.Left_Leg.K[5]*(x_set-chassis_move.Leg_State.kf_x)	
		-chassis_move.Left_Leg.K[7]*limit_symmetric((dx_set-chassis_move.Leg_State.kf_dx),OutPowerJointDx)				
		+chassis_move.Left_Leg.K[9]*(chassis_move.Leg_State.phi)	
		+chassis_move.Left_Leg.K[11]*chassis_move.Leg_State.d_phi		
		);
		chassis_move.Right_Leg.Tp=
		-(0
		+chassis_move.Right_Leg.K[1]*(chassis_move.Leg_State.theta-pitchToBadyBalance)		
		+chassis_move.Right_Leg.K[3]*chassis_move.Leg_State.d_theta	
		-chassis_move.Right_Leg.K[5]*(x_set-chassis_move.Leg_State.kf_x)	
		-chassis_move.Right_Leg.K[7]*limit_symmetric((dx_set-chassis_move.Leg_State.kf_dx),OutPowerJointDx)				
		+chassis_move.Right_Leg.K[9]*(chassis_move.Leg_State.phi)	
		+chassis_move.Right_Leg.K[11]*chassis_move.Leg_State.d_phi			
		);
		
		//对于刚加速时转弯，可能会倾斜并且触地，本质是转弯的扭矩影响平衡了，所以自己这里有个限幅
		if(fabs((chassis_move.Right_Leg.leg_phi0+chassis_move.Left_Leg.leg_phi0)/2-1.57f)>=0.45f)
		{
			chassis_move.Yaw_turn=limit_symmetric(chassis_move.Yaw_turn,fabs(chassis_move.Right_Leg.Tp)/2);
		}
		
					if(chassis_move.chassis_jump_stage==CONTRACTING_LEGS||chassis_move.chassis_jump_stage==EXTENDING_LEGS)
					{
					chassis_move.Wheel_Left.Tp=	
					(0
					+chassis_move.Left_Leg.K[0]*(chassis_move.Leg_State.theta-0.25)//在跳跃离地前给个神秘的偏置有利于身体在空中平衡，本质应该是离地前轮子旋转打滑了		
					+chassis_move.Left_Leg.K[2]*chassis_move.Leg_State.d_theta		
					+chassis_move.Left_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)				
					+chassis_move.Left_Leg.K[6]*(dx_set-chassis_move.Leg_State.kf_dx)		
					+chassis_move.Left_Leg.K[8]*(chassis_move.Leg_State.phi)		
					+chassis_move.Left_Leg.K[10]*(chassis_move.Leg_State.d_phi)	
					);
					chassis_move.Wheel_Right.Tp=	
					-(0
					+chassis_move.Right_Leg.K[0]*(chassis_move.Leg_State.theta-0.25)			
					+chassis_move.Right_Leg.K[2]*chassis_move.Leg_State.d_theta		
					+chassis_move.Right_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)				
					+chassis_move.Right_Leg.K[6]*(dx_set-chassis_move.Leg_State.kf_dx)		
					+chassis_move.Right_Leg.K[8]*(chassis_move.Leg_State.phi)		
					+chassis_move.Right_Leg.K[10]*(chassis_move.Leg_State.d_phi)	
					);
					}
		chassis_move.Wheel_Left.Tp=limit_symmetric(chassis_move.Wheel_Left.Tp,Maxout_3508);
		chassis_move.Wheel_Right.Tp=limit_symmetric(chassis_move.Wheel_Right.Tp,Maxout_3508);
		
		chassis_move.Wheel_Left.set_current=limit_symmetric((chassis_move.Wheel_Left.Tp-chassis_move.Yaw_turn/2),Maxout_3508)*TorqueToCurrent_3508*(268/17)/13.94f;//20*16384/0.3f/0.820941232f;
		chassis_move.Wheel_Right.set_current=limit_symmetric((chassis_move.Wheel_Right.Tp-chassis_move.Yaw_turn/2),Maxout_3508)*TorqueToCurrent_3508*(268/17)/13.94f;//20*16384/0.3f/0.820941232f;//((268/17)/(3591/187));

		//在这里加功率限制的函数，超级丑陋的功率控制，参考了港科轮腿功率控制和狼牙23功率控制////////////////////////////////////////////////////////////////////////////			
				Chassis_Power_Control();
				
		chassis_move.Left_Leg.Fn_flag=0;
		chassis_move.Right_Leg.Fn_flag=0;
		//防劈叉PID计算
		chassis_move.Coordinate_Tp=chassis_move.Coordinate_Tp_P*(chassis_move.Left_Leg.leg_phi0-chassis_move.Right_Leg.leg_phi0)+chassis_move.Coordinate_Tp_D*(chassis_move.Left_Leg.leg_d_phi0-chassis_move.Right_Leg.leg_d_phi0);
		
		//参考alan哥的话的KNN离地检测，但是自己采集的数据好像不太好，只有竖值抱着的时候腿和轮子才是松的，但是仍然可以下台阶和飞坡
		//原本采用离心力监测方案，可是在带气弹簧后容易误判导致抖动。（也是自己笨，气弹簧的补充本来不应该算入支持力里的）
	float raw_state[10] = {
			chassis_move.Leg_State.theta,    
			chassis_move.Leg_State.d_theta,   
			chassis_move.Leg_State.kf_x,      
			chassis_move.Leg_State.kf_dx,    
			chassis_move.Leg_State.phi,      
			chassis_move.Leg_State.d_phi,     
			chassis_move.Left_Leg.F,         
			chassis_move.Right_Leg.F,         
			chassis_move.Right_Leg.Tp,        
			chassis_move.Left_Leg.Tp          
	};

    confidence = knn_predict(raw_state);

    if (confidence >= THRESHOLD) {
        // 判断为离地
        liftoff_detected = 1;
    } else {
        liftoff_detected = 0;
    }
					
			//跳跃时同时进入离地检测
			if(liftoff_detected||(chassis_move.JumpFlyFlag==1&&chassis_move.Right_Leg.Fn_flag==1))
			{
				chassis_move.Left_Leg.Fn_flag=1;
				chassis_move.Left_Leg.Tp=
				-(0
				+chassis_move.Left_Leg.K[1]*(chassis_move.Leg_State.left_theta)
				+chassis_move.Left_Leg.K[3]*chassis_move.Leg_State.left_d_theta			
				);
				chassis_move.Wheel_Left.set_current=0;
				chassis_move.Coordinate_Tp=0;
				
						if(chassis_move.JumpFlyFlag==1)
						{
							chassis_move.Left_Leg.Tp=
							-(0
							+chassis_move.Left_Leg.K[1]*(chassis_move.Leg_State.theta)	
							+chassis_move.Left_Leg.K[3]*chassis_move.Leg_State.d_theta	
							);
						}
				
			}
			if(liftoff_detected||(chassis_move.JumpFlyFlag==1&&chassis_move.Left_Leg.Fn_flag==1))
			{
				chassis_move.Right_Leg.Fn_flag=1;
				chassis_move.Right_Leg.Tp=
				-(0
				+chassis_move.Right_Leg.K[1]*(chassis_move.Leg_State.right_theta)		
				+chassis_move.Right_Leg.K[3]*chassis_move.Leg_State.right_d_theta
				);
				chassis_move.Wheel_Right.set_current=0;
				chassis_move.Coordinate_Tp=0;
				
						if(chassis_move.JumpFlyFlag==1)
						{
							chassis_move.Right_Leg.Tp=
							-(0
							+chassis_move.Right_Leg.K[1]*(chassis_move.Leg_State.right_theta)		
							+chassis_move.Right_Leg.K[3]*chassis_move.Leg_State.right_d_theta
							);
						}
			}

		//计算平衡腿部力矩-
		chassis_move.Left_Leg.Tp=chassis_move.Left_Leg.Tp-chassis_move.Coordinate_Tp;//-LeftSpringForceForTp;
		chassis_move.Right_Leg.Tp=chassis_move.Right_Leg.Tp+chassis_move.Coordinate_Tp;//-RightSpringForceForTp;
			
		/*正方向看关节电机，逆时针为负*/
		//关节所需力矩解算到各个关节电机
		float motor_torque_left[2];
		float motor_torque_right[2];
		if (rm26_leg_vmc(
				&chassis_move.Left_Leg.model,
				&chassis_move.Left_Leg.model_pose,
				(float)chassis_move.Left_Leg.F,
				(float)chassis_move.Left_Leg.Tp,
				motor_torque_left) == RM26_LEG_OK) {
			chassis_move.Left_Leg.T[0] = motor_torque_left[0];
			chassis_move.Left_Leg.T[1] = motor_torque_left[1];
			chassis_move.Joint_Left_Ahead.set_Tp =
				rm26_leg_torque_command(&chassis_move.Left_Leg.model, 0U,
					(float)chassis_move.Left_Leg.T[0]);
			chassis_move.Joint_Left_Back.set_Tp =
				rm26_leg_torque_command(&chassis_move.Left_Leg.model, 1U,
					(float)chassis_move.Left_Leg.T[1]);
		} else {
			chassis_move.Joint_Left_Back.set_Tp = 0.0f;
			chassis_move.Joint_Left_Ahead.set_Tp = 0.0f;
		}

		if (rm26_leg_vmc(
				&chassis_move.Right_Leg.model,
				&chassis_move.Right_Leg.model_pose,
				(float)chassis_move.Right_Leg.F,
				(float)chassis_move.Right_Leg.Tp,
				motor_torque_right) == RM26_LEG_OK) {
			chassis_move.Right_Leg.T[0] = motor_torque_right[0];
			chassis_move.Right_Leg.T[1] = motor_torque_right[1];
			chassis_move.Joint_Right_Ahead.set_Tp =
				rm26_leg_torque_command(&chassis_move.Right_Leg.model, 0U,
					(float)chassis_move.Right_Leg.T[0]);
			chassis_move.Joint_Right_Back.set_Tp =
				rm26_leg_torque_command(&chassis_move.Right_Leg.model, 1U,
					(float)chassis_move.Right_Leg.T[1]);
		} else {
			chassis_move.Joint_Right_Back.set_Tp = 0.0f;
			chassis_move.Joint_Right_Ahead.set_Tp = 0.0f;
		}
}


#define   MOTOR_3508_R 0.0989f//电阻常数
#define   MOTOR_3508_K 0.001709f
#define   MOTOR_3508_P 8.186f//热损耗和静息损耗常数
#define   RM3508_CURRENT_RATIO 20.0f/16384.0f//电流映射
		float Mright,Mleft,UleftSpeed,UrightSpeed,Uyaw,BlancePower,RemainPower,MovePower,TurnPower;
		float MleftToCurrent,MrightToCurrent,UyawToCurrent,UleftSpeedToCurrent,UrightSpeedToCurrent;
static void Chassis_Power_Control(void)
{
	//功率预测
	chassis_move.chassisPowerControl.ChassisPowerPredict=(0
	+MOTOR_3508_K*abs(chassis_move.Wheel_Left.set_current)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.chassis_motor_measure->speed_rpm)
	+MOTOR_3508_K*abs(chassis_move.Wheel_Right.set_current)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.chassis_motor_measure->speed_rpm)
	+MOTOR_3508_R*abs(chassis_move.Wheel_Left.set_current)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.set_current)*RM3508_CURRENT_RATIO
	+MOTOR_3508_R*abs(chassis_move.Wheel_Right.set_current)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.set_current)*RM3508_CURRENT_RATIO
	+MOTOR_3508_P
	+MOTOR_3508_P
	);
	
	//当预测的功率超出当前功率上限时
	if(((chassis_move.chassisPowerControl.ChassisPowerPredict>=TwoBoardControlGimbal.chassis_power_limit)&&(SuperCap.capEnergy<100)&&chassis_move.vx_set==0)||SuperCap.capEnergy<50)//TwoBoardControlGimbal.ChassisPower
	{
		chassis_move.ChassisPowerOutFlag=1;
		Mleft=// 左腿保持平衡扭矩
		(0
		+chassis_move.Left_Leg.K[0]*(chassis_move.Leg_State.theta-pitchToBadyBalance)//JumpThetaToMid是为了保持原地平衡的补充，JumpThetaToMid是跳跃时保证姿态		
		+chassis_move.Left_Leg.K[2]*chassis_move.Leg_State.d_theta		
		+chassis_move.Left_Leg.K[8]*(chassis_move.Leg_State.phi)		
		+chassis_move.Left_Leg.K[10]*(chassis_move.Leg_State.d_phi)	
		);
		Mright=//右腿保持平衡扭矩	
		-(0
		+chassis_move.Right_Leg.K[0]*(chassis_move.Leg_State.theta-pitchToBadyBalance)			
		+chassis_move.Right_Leg.K[2]*chassis_move.Leg_State.d_theta		
		+chassis_move.Right_Leg.K[8]*(chassis_move.Leg_State.phi)		
		+chassis_move.Right_Leg.K[10]*(chassis_move.Leg_State.d_phi)	
		);
		Uyaw=chassis_move.Yaw_turn;//旋转扭矩
		UleftSpeed=//左腿前进扭矩
		(-
		+chassis_move.Left_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)				
		+chassis_move.Left_Leg.K[6]*(dx_set-chassis_move.Leg_State.kf_dx)	
		);
		UrightSpeed=//右腿前进扭矩
		(-
		+chassis_move.Right_Leg.K[4]*(x_set-chassis_move.Leg_State.kf_x)				
		+chassis_move.Right_Leg.K[6]*(dx_set-chassis_move.Leg_State.kf_dx)	
		);
		
		/*底盘保持平衡所需功率*/
		MleftToCurrent=Mleft*TorqueToCurrent_3508*(268/17)/13.94f;
		MrightToCurrent=Mright*TorqueToCurrent_3508*(268/17)/13.94f;
		BlancePower=
		(0
			+MOTOR_3508_K*fabs(MleftToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.chassis_motor_measure->speed_rpm)
			+MOTOR_3508_K*fabs(MrightToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.chassis_motor_measure->speed_rpm)
			+MOTOR_3508_R*fabs(MleftToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.set_current)*RM3508_CURRENT_RATIO
			+MOTOR_3508_R*fabs(MrightToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.set_current)*RM3508_CURRENT_RATIO
			+MOTOR_3508_P
			+MOTOR_3508_P
		);

		/*底盘移动需要的功率*/
		UleftSpeedToCurrent=UleftSpeed*TorqueToCurrent_3508*(268/17)/13.94f;
		UrightSpeedToCurrent=UrightSpeed*TorqueToCurrent_3508*(268/17)/13.94f;
		MovePower=
		(0
			+MOTOR_3508_K*fabs(UleftSpeedToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.chassis_motor_measure->speed_rpm)
			+MOTOR_3508_K*fabs(UrightSpeedToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.chassis_motor_measure->speed_rpm)
			+MOTOR_3508_R*fabs(UleftSpeedToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.set_current)*RM3508_CURRENT_RATIO
			+MOTOR_3508_R*fabs(UrightSpeedToCurrent)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.set_current)*RM3508_CURRENT_RATIO
		);
		/*底盘旋转需要的功率*/
		UyawToCurrent=Uyaw*TorqueToCurrent_3508*(268/17)/13.94f;
		TurnPower=
		(0
			+MOTOR_3508_K*fabs(UyawToCurrent/2)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.chassis_motor_measure->speed_rpm)
			+MOTOR_3508_K*fabs(UyawToCurrent/2)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.chassis_motor_measure->speed_rpm)
			+MOTOR_3508_R*fabs(UyawToCurrent/2)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Left.set_current)*RM3508_CURRENT_RATIO
			+MOTOR_3508_R*fabs(UyawToCurrent/2)*RM3508_CURRENT_RATIO*abs(chassis_move.Wheel_Right.set_current)*RM3508_CURRENT_RATIO
		);
		
		//除保持平衡以外的剩余功率
		RemainPower=chassis_move.chassisPowerControl.ChassisPowerPredict-BlancePower;
		if(RemainPower<0)
		{
			RemainPower=0;
		}
		
		//衰减功率
		chassis_move.Wheel_Left.Tp=Mleft+UleftSpeed/(MovePower+TurnPower)*RemainPower*0.5f-Uyaw/2/(MovePower+TurnPower)*RemainPower*0.5f;//这里是固定衰减，最好肯定是可变衰减
		chassis_move.Right_Leg.Tp=Mright+UrightSpeed/(MovePower+TurnPower)*RemainPower*0.5f-Uyaw/2/(MovePower+TurnPower)*RemainPower*0.5f;
		if(chassis_move.vx_set==0)//不移动超功率的情况
		{
		chassis_move.Wheel_Left.Tp=Mleft+UleftSpeed/(MovePower+TurnPower)*RemainPower*0-Uyaw/2/(MovePower+TurnPower)*RemainPower*1;
		chassis_move.Right_Leg.Tp=Mright+UrightSpeed/(MovePower+TurnPower)*RemainPower*0-Uyaw/2/(MovePower+TurnPower)*RemainPower*1;
		}
		
		//重新设置电流
		chassis_move.Wheel_Left.Tp=limit_symmetric(chassis_move.Wheel_Left.Tp,Maxout_3508);
		chassis_move.Wheel_Right.Tp=limit_symmetric(chassis_move.Wheel_Right.Tp,Maxout_3508);
		chassis_move.Wheel_Left.set_current=(chassis_move.Wheel_Left.Tp)*TorqueToCurrent_3508*(268/17)/13.94f;//20*16384/0.3f/0.820941232f;
		chassis_move.Wheel_Right.set_current=(chassis_move.Wheel_Right.Tp)*TorqueToCurrent_3508*(268/17)/13.94f;//20*16384/0.3f/0.820941232f;//((268/17)/(3591/187));

	}
}
