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
		(float)leg->hip_q2,
		(float)leg->hip_q1,
		&q1_set,
		&q2_set);
	if (status != RM26_LEG_OK) {
		leg->hip_q1_set = (float)leg->hip_q1;
		leg->hip_q2_set = (float)leg->hip_q2;
		return 0U;
	}

	/* Inverse output is model order (ahead/OE first, back/OB second),
	 * while hip_q1/hip_q2 remain raw CAN order (back, ahead). */
	leg->hip_q1_set = q2_set;
	leg->hip_q2_set = q1_set;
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

static void chassis_stay_FAILING(void)
{
		if (!chassis_prepare_leg_position_control()) {
			chassis_clear_leg_outputs();
			return;
		}
		chassis_move.Wheel_Left.set_current=0;
		chassis_move.Wheel_Right.set_current=0;
		//逆解腿部，用于起立
	
		gimbal_PID_calc(&chassis_move.Joint_Right_Ahead.JointAngle,chassis_move.Right_Leg.hip_q2,chassis_move.Right_Leg.hip_q2_set);
		PID_calc(&chassis_move.Joint_Right_Ahead.JointSpeed,chassis_move.Right_Leg.hip_d_q2,chassis_move.Joint_Right_Ahead.JointAngle.out);
		chassis_move.Joint_Right_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Right_Leg.model, 0U, chassis_move.Joint_Right_Ahead.JointSpeed.out);
		gimbal_PID_calc(&chassis_move.Joint_Right_Back.JointAngle,chassis_move.Right_Leg.hip_q1,chassis_move.Right_Leg.hip_q1_set);
		PID_calc(&chassis_move.Joint_Right_Back.JointSpeed,chassis_move.Right_Leg.hip_d_q1,chassis_move.Joint_Right_Back.JointAngle.out);
		chassis_move.Joint_Right_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Right_Leg.model, 1U, chassis_move.Joint_Right_Back.JointSpeed.out);

	
		gimbal_PID_calc(&chassis_move.Joint_Left_Ahead.JointAngle,chassis_move.Left_Leg.hip_q2,chassis_move.Left_Leg.hip_q2_set);
		PID_calc(&chassis_move.Joint_Left_Ahead.JointSpeed,chassis_move.Joint_Left_Ahead.chassis_motor_measure->Speed,chassis_move.Joint_Left_Ahead.JointAngle.out);
		chassis_move.Joint_Left_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 0U, chassis_move.Joint_Left_Ahead.JointSpeed.out);
		gimbal_PID_calc(&chassis_move.Joint_Left_Back.JointAngle,chassis_move.Left_Leg.hip_q1,chassis_move.Left_Leg.hip_q1_set);
		PID_calc(&chassis_move.Joint_Left_Back.JointSpeed,chassis_move.Joint_Left_Back.chassis_motor_measure->Speed,chassis_move.Joint_Left_Back.JointAngle.out);
		chassis_move.Joint_Left_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 1U, chassis_move.Joint_Left_Back.JointSpeed.out);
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
			chassis_move.Joint_Left_Ahead.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 0U, chassis_move.Joint_Left_Ahead.JointSpeed.out);
			
			gimbal_PID_calc(&chassis_move.Joint_Left_Back.JointAngle,chassis_move.Left_Leg.hip_q1,chassis_move.Left_Leg.hip_q1_set);
			PID_calc(&chassis_move.Joint_Left_Back.JointSpeed,chassis_move.Joint_Left_Back.chassis_motor_measure->Speed,chassis_move.Joint_Left_Back.JointAngle.out);
			chassis_move.Joint_Left_Back.set_Tp=rm26_leg_torque_command(&chassis_move.Left_Leg.model, 1U, chassis_move.Joint_Left_Back.JointSpeed.out);
}
