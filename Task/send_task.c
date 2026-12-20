//主要是给关节四个电机发消息，我一开始旋转的是MIT模式，所以变成了这样，也许用一拖四模式会好一点

#include "send_task.h"
#include "chassis_motor_output.h"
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
            chassis_motor_output_send();
            vTaskDelay(1);
#else
			/* 测试模式下只由 test_task 控制右侧髋关节。 */
			vTaskDelay(1);
#endif
	}
	
}
