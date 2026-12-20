//主要是给关节四个电机发消息，我一开始旋转的是MIT模式，所以变成了这样，也许用一拖四模式会好一点

#include "send_task.h"
#if defined(CHASSIS_CONTROL_INTEGRATION)
#include "chassis_control.h"
#endif
#include "detect_task.h"
#include "Freertos.h"
#include "task.h"
#include "CAN_receive.h"
#include "chassis_task.h"
// #include "USART7_Receive.h" /* 暂停旧 UART7 调试输出 */
#include "user_lib.h"
#include "Image_Trans_Receive.h"
#include "test_task.h"

extern chassis_move_t chassis_move;//底盘运动数据
static uint8_t SendFrequencyflag=0;
void send_task(void *pvParameters)
{
  //空闲一段时间
    vTaskDelay(610);
	
	while(1)
	{			
			/* 暂停旧 UART7 48 字节调试帧；其数据来自未运行的 chassis_task。 */
			// user_send_data();
			SendFrequencyflag++;
			if(SendFrequencyflag>=2)
			{
			SendFrequencyflag=0;
			chassisToGimbal();//给上云台发消息
			}
#if !ONE_LEG_TEST_ENABLE
#if defined(CHASSIS_CONTROL_INTEGRATION)
    chassis_output_snapshot_t output = {0};
    (void)chassis_control_get_output(&output);
#endif
	//关节电机掉线时电机电流置零
	if(toe_is_error(CHASSIS_MOTOR1_TOE) || toe_is_error(CHASSIS_MOTOR2_TOE) || toe_is_error(CHASSIS_MOTOR3_TOE) || toe_is_error(CHASSIS_MOTOR4_TOE) || toe_is_error(CHASSIS_MOTOR5_TOE) || toe_is_error(CHASSIS_MOTOR6_TOE))
	{
		CAN_cmd_joint1(0);
		CAN_cmd_joint3(0);
		My_delay_us(200);
		CAN_cmd_joint2(0);
		CAN_cmd_joint4(0);
		vTaskDelay(1);
	}
		//当遥控器掉线的时候，发送给底盘电机零电流.
		if (toe_is_error(DBUS_TOE))
		{
			CAN_cmd_joint1(0);
			CAN_cmd_joint3(0);
			My_delay_us(200);//看别人帖子提到来回时间是126us，因为实际freertos的1ms也没有跑满，所以这里改为硬等200us，后续优化从这里下手
			CAN_cmd_joint2(0);
			CAN_cmd_joint4(0);
			vTaskDelay(1);
		}
		else
		{
			if(chassis_move.chassis_mode==CHASSIS_ZERO_FORCE)
			{
				
			CAN_cmd_joint1(0);
			CAN_cmd_joint3(0);
			My_delay_us(200);
			CAN_cmd_joint2(0);
			CAN_cmd_joint4(0);
			vTaskDelay(1);
			}
			else
			{				
//			CAN_cmd_joint1(0);
//			CAN_cmd_joint3(0);
//			My_delay_us(200);
//			CAN_cmd_joint2(0);
//			CAN_cmd_joint4(0);
//			vTaskDelay(1);
//				
			CAN_cmd_joint1(
#if defined(CHASSIS_CONTROL_INTEGRATION)
                output.joint[0]
#else
                chassis_move.Joint_Right_Back.set_Tp
#endif
            );//chassis_move.Joint_Right_Back.set_Tp
			CAN_cmd_joint3(
#if defined(CHASSIS_CONTROL_INTEGRATION)
                output.joint[2]
#else
                chassis_move.Joint_Left_Ahead.set_Tp
#endif
            );//chassis_move.Joint_Left_Ahead.set_Tp
			My_delay_us(200);
			CAN_cmd_joint2(
#if defined(CHASSIS_CONTROL_INTEGRATION)
                output.joint[1]
#else
                chassis_move.Joint_Right_Ahead.set_Tp
#endif
            );//chassis_move.Joint_Right_Ahead.set_Tp
			CAN_cmd_joint4(
#if defined(CHASSIS_CONTROL_INTEGRATION)
                output.joint[3]
#else
                chassis_move.Joint_Left_Back.set_Tp
#endif
            );//chassis_move.Joint_Left_Back.set_Tp
			vTaskDelay(1);
			}
			
		}
		
#else
			/* 测试模式下只由 test_task 控制右侧髋关节。 */
			vTaskDelay(1);
#endif
	}
	
}
