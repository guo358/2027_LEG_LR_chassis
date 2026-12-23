#include "CAN_receive.h"
#include "chassis_input.h"
#include "wheel_drive.h"
#include "main.h"
#include "detect_task.h"
#include "user_lib.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#include "chassis_task.h"
extern chassis_move_t chassis_move;//底盘运动数据

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

motor_measure_t motor_chassis[2];
Joint_Motor_t Joint_motor[4];
TwoBoardControlGimbal_t TwoBoardControlGimbal;
SuperCap_t SuperCap;
static void Calc_Motor_Angle(motor_measure_t *motor, int polarity);
static float DM_J8009_uint_to_float(int x,float x_min,float x_max,int bits);

static void can_send_std8(FDCAN_HandleTypeDef *hfdcan, uint32_t id, const uint8_t data[8])
{
  FDCAN_TxHeaderTypeDef header = {0};
  header.Identifier = id;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = FDCAN_DLC_BYTES_8;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  header.MessageMarker = 0;
  taskENTER_CRITICAL();
  (void)HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, (uint8_t *)data);
  taskEXIT_CRITICAL();
}

// hal库CAN回调函数,接收电机数据
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef rx_header;
	uint8_t rx_data[64]; /* HAL copies the payload before we can validate DLC. */

	if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) return;
	if (rx_header.IdType != FDCAN_STANDARD_ID || rx_header.RxFrameType != FDCAN_DATA_FRAME ||
	    rx_header.DataLength != FDCAN_DLC_BYTES_8) return;
	switch (rx_header.Identifier)
	{
		case 0x201: //左轮
		{
			if (hfdcan != &hfdcan1) return;
			motor_chassis[0].last_ecd=motor_chassis[0].ecd;
			motor_chassis[0].temperate=rx_data[6];
			motor_chassis[0].ecd=(rx_data[0]<<8|rx_data[1]);
			motor_chassis[0].speed_rpm=(rx_data[2]<<8|rx_data[3]);
			motor_chassis[0].given_current=(rx_data[4]<<8|rx_data[5]);
			motor_chassis[0].Torque = LR_WHEEL_LEFT_POLARITY * motor_chassis[0].given_current * LR_WHEEL_NM_PER_COUNT;
			motor_chassis[0].speed_rads = LR_WHEEL_LEFT_POLARITY * motor_chassis[0].speed_rpm * LR_WHEEL_RAD_PER_RPM;
			Calc_Motor_Angle(&motor_chassis[0], LR_WHEEL_LEFT_POLARITY);
			motor_chassis[0].last_angle=motor_chassis[0].angle;
			detect_hook(CHASSIS_MOTOR1_TOE);
			break;
		}
		case 0x202: //右轮
		{
			if (hfdcan != &hfdcan2) return;
			motor_chassis[1].last_ecd=motor_chassis[1].ecd;
			motor_chassis[1].temperate=rx_data[6];
			motor_chassis[1].ecd=(rx_data[0]<<8|rx_data[1]);
			motor_chassis[1].speed_rpm=(rx_data[2]<<8|rx_data[3]);
			motor_chassis[1].given_current=(rx_data[4]<<8|rx_data[5]);
			motor_chassis[1].Torque = LR_WHEEL_RIGHT_POLARITY * motor_chassis[1].given_current * LR_WHEEL_NM_PER_COUNT;
			motor_chassis[1].speed_rads = LR_WHEEL_RIGHT_POLARITY * motor_chassis[1].speed_rpm * LR_WHEEL_RAD_PER_RPM;
			Calc_Motor_Angle(&motor_chassis[1], LR_WHEEL_RIGHT_POLARITY);
			motor_chassis[1].last_angle=motor_chassis[1].angle;
			detect_hook(CHASSIS_MOTOR2_TOE);
			break;
		}
		/* DM feedback Master ID = 0x010 + CAN ID. Commands still use IDs 1..4. */
		case 0x011: // right rear
		case 0x012: // right front
		case 0x013: // left front
		case 0x014: // left rear
		{
			static const uint8_t toe[] = {CHASSIS_MOTOR3_TOE, CHASSIS_MOTOR4_TOE,
			                              CHASSIS_MOTOR5_TOE, CHASSIS_MOTOR6_TOE};
			const unsigned index = rx_header.Identifier - 0x011U;
			if (hfdcan != (index < 2U ? &hfdcan2 : &hfdcan1)) return;
			if ((rx_data[0] & 0x0FU) != index + 1U) return;

			Joint_Motor_t *joint = &Joint_motor[index];
			const int position = (rx_data[1] << 8) | rx_data[2];
			const int speed = (rx_data[3] << 4) | (rx_data[4] >> 4);
			const int torque = ((rx_data[4] & 0x0F) << 8) | rx_data[5];
			joint->Status = rx_data[0] >> 4;
			joint->Position = DM_J8009_uint_to_float(position, DM_J8009_PMIN, DM_J8009_PMAX, 16);
			joint->Speed = DM_J8009_uint_to_float(speed, DM_J8009_VMIN, DM_J8009_VMAX, 12);
			joint->Torque = DM_J8009_uint_to_float(torque, DM_J8009_TMIN, DM_J8009_TMAX, 12);
			detect_hook(toe[index]);
			break;
		}
		case 0x081: //来自云台板的消息控制底盘
		{
			if (hfdcan != &hfdcan3) return;
			gimbal_can_input.vx_set=(((int8_t)rx_data[0])*0.1f);//8位范围是-128~127，所以将（实际值*10）作为协议，实现正负值和保留一位精度
			gimbal_can_input.vy_set=(((int8_t)rx_data[1])*0.1f);
			gimbal_can_input.roll_set=((int8_t)(rx_data[2])*0.01f);
			gimbal_can_input.legL_mode=rx_data[3];
			gimbal_can_input.mode=rx_data[4];
			gimbal_can_input.relative_angle_yaw=(int32_t)(((uint32_t)rx_data[5]<<24)|((uint32_t)rx_data[6]<<16)|((uint32_t)rx_data[7]<<8))*0.000001f;//将（实际值*1000000）作为协议，实现正负值和保留6位精度
			chassis_input_can_received();
			break;
		}
		case 0x082: //来自云台板的消息控制底盘
		{
			if (hfdcan != &hfdcan3) return;
			gimbal_can_input.chassis_power_limit=rx_data[0]>>8|rx_data[1];
			gimbal_can_input.buffer_energy_chassis=rx_data[2]>>8|rx_data[3];
			gimbal_can_input.LeftLengthSet=(((int8_t)rx_data[4])*0.01f);
			gimbal_can_input.LeftPhi0Set=(((int8_t)rx_data[5])*0.1f);
			gimbal_can_input.RightLengthSet=(((int8_t)rx_data[6])*0.01f);
			gimbal_can_input.RightPhi0Set=(((int8_t)rx_data[7])*0.1f);
			chassis_input_aux_received();
			break;
		}
		case 0x051: //超级电容控制板消息
		{
			if (hfdcan != &hfdcan3) return;
			SuperCap.errorCode=rx_data[0];
			uint8_t power_bytes[4] = {rx_data[1], rx_data[2], rx_data[3], rx_data[4]};
      memcpy(&SuperCap.chassisPower, power_bytes, 4);//需要调用<string.h>
			SuperCap.chassisPowerLimit = (uint16_t)rx_data[5] | ((uint16_t)rx_data[6] << 8);
			SuperCap.capEnergy=rx_data[7];
			break;
		}
		
		default:
		{
			break;
		}
	}
}

//底盘给云台发消息
void chassisToGimbal(void)
{
  uint8_t tx_data[8];
  tx_data[0] = (int8_t)(chassis_move.Left_Leg.leg_phi0*10);
  tx_data[1] = (int8_t)(chassis_move.Left_Leg.leg_L*100);
  tx_data[2] = (int8_t)(chassis_move.Right_Leg.leg_phi0*10);
  tx_data[3] = (int8_t)(chassis_move.Right_Leg.leg_L*100);
  tx_data[4] = chassis_move.chassis_state;
  tx_data[5] = 0x00;
  tx_data[6] = 0x00;
  tx_data[7] = 0x00;
  can_send_std8(&hfdcan3, 0x031U, tx_data);
}

//数据限幅
float Data_Clipping(float Data,float Data_Min,float Data_Max)
{
	if(Data>Data_Max)return Data_Max;
	else if(Data<Data_Min)return Data_Min;
	return Data;
}

//根据DM_J8009通信协议，将整型uint转换成浮点数float
static float DM_J8009_uint_to_float(int x,float x_min,float x_max,int bits)
{
	float span=x_max-x_min;
	float offset=x_min;
	return (float)(((float)x)*span/((float)(1<<bits)-1)+offset);
}

//根据DM_J8009通信协议，将浮点数float转换成整型uint
uint16_t DM_J8009_float_to_uint(float x,float x_min,float x_max,int bits)
{
	float span=x_max-x_min;
	float offset=x_min;
	return (uint16_t)((x-offset)/span*((float)((1<<bits)-1)));
}

//发送关节电机扭矩
extern void CAN_cmd_joint1(float Tor) 
{
  Tor=Data_Clipping(Tor,DM_J8009_TMIN,DM_J8009_TMAX);
  uint16_t Torque=DM_J8009_float_to_uint(Tor,DM_J8009_TMIN,DM_J8009_TMAX,12);
  uint8_t tx_data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                        (uint8_t)(Torque >> 8), (uint8_t)(Torque & 0x00FFU)};
  can_send_std8(&hfdcan2, 0x01U, tx_data);
}

//发送关节电机扭矩
extern void CAN_cmd_joint2(float Tor) 
{
  Tor=Data_Clipping(Tor,DM_J8009_TMIN,DM_J8009_TMAX);
  uint16_t Torque=DM_J8009_float_to_uint(Tor,DM_J8009_TMIN,DM_J8009_TMAX,12);
  uint8_t tx_data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                        (uint8_t)(Torque >> 8), (uint8_t)(Torque & 0x00FFU)};
  can_send_std8(&hfdcan2, 0x02U, tx_data);
}

//发送关节电机扭矩
extern void CAN_cmd_joint3(float Tor) 
{
  Tor=Data_Clipping(Tor,DM_J8009_TMIN,DM_J8009_TMAX);
  uint16_t Torque=DM_J8009_float_to_uint(Tor,DM_J8009_TMIN,DM_J8009_TMAX,12);
  uint8_t tx_data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                        (uint8_t)(Torque >> 8), (uint8_t)(Torque & 0x00FFU)};
  can_send_std8(&hfdcan1, 0x03U, tx_data);
}

//发送关节电机扭矩
extern void CAN_cmd_joint4(float Tor) 
{
  Tor=Data_Clipping(Tor,DM_J8009_TMIN,DM_J8009_TMAX);
  uint16_t Torque=DM_J8009_float_to_uint(Tor,DM_J8009_TMIN,DM_J8009_TMAX,12);
  uint8_t tx_data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                        (uint8_t)(Torque >> 8), (uint8_t)(Torque & 0x00FFU)};
  can_send_std8(&hfdcan1, 0x04U, tx_data);
}

extern void CAN_cmd_wheel_right(int16_t current)
{
  uint8_t tx_data[8] = {0x00, 0x00, (uint8_t)(current >> 8), (uint8_t)current,
                        0x00, 0x00, 0x00, 0x00};
  can_send_std8(&hfdcan2, 0x200U, tx_data);
}

extern void CAN_cmd_wheel_left(int16_t current)
{
  uint8_t tx_data[8] = {(uint8_t)(current >> 8), (uint8_t)current, 0x00, 0x00,
                        0x00, 0x00, 0x00, 0x00};
  can_send_std8(&hfdcan1, 0x200U, tx_data);
}

//获取轮毂电机指针
const motor_measure_t *get_wheel_left_measure_point(void)
{
  return &motor_chassis[0];
}

//获取轮毂电机指针
const motor_measure_t *get_wheel_right_measure_point(void)
{
  return &motor_chassis[1];
}
//获取关节电机指针
const Joint_Motor_t *get_joint_right_back_measure_point(void)
{
  return &Joint_motor[0];
}
//获取关节电机指针
const Joint_Motor_t *get_joint_right_ahead_measure_point(void)
{
  return &Joint_motor[1];
}
//获取关节电机指针
const Joint_Motor_t *get_joint_left_ahead_measure_point(void)
{
  return &Joint_motor[2];
}
//获取关节电机指针
const Joint_Motor_t *get_joint_left_back_measure_point(void)
{
  return &Joint_motor[3];
}

//计算轮毂电机旋转的角度
void Calc_Motor_Angle(motor_measure_t *motor, int polarity)
{

	if (motor->ecd - motor->last_ecd > 4095.5)
	{
		motor->round--;
	}
	else if (motor->ecd - motor->last_ecd < -4095.5)
	{
		motor->round++;
	}	

	motor->angle = polarity * (motor->round * 8192.0f + motor->ecd) * LR_WHEEL_RAD_PER_COUNT;
}

//关节电机1初始化
static void CAN_cmd_joint1_Init(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  can_send_std8(&hfdcan2, 0x01U, tx_data);
}

static void CAN_cmd_joint1_enable(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
  can_send_std8(&hfdcan2, 0x01U, tx_data);
}

//关节电机2初始化
static void CAN_cmd_joint2_Init(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  can_send_std8(&hfdcan2, 0x02U, tx_data);
}

static void CAN_cmd_joint2_enable(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
  can_send_std8(&hfdcan2, 0x02U, tx_data);
}

//关节电机3初始化
static void CAN_cmd_joint3_Init(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  can_send_std8(&hfdcan1, 0x03U, tx_data);
}

static void CAN_cmd_joint3_enable(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
  can_send_std8(&hfdcan1, 0x03U, tx_data);
}

//关节电机4初始化
static void CAN_cmd_joint4_Init(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  can_send_std8(&hfdcan1, 0x04U, tx_data);
}

static void CAN_cmd_joint4_enable(void) 
{
  const uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
  can_send_std8(&hfdcan1, 0x04U, tx_data);
}

//关节电机初始化（非阻塞 20 ms 节流，逐电机独立处理）
void Joint_motor_Init(void)
{
  static uint32_t last_ms = 0U;
  uint32_t now = HAL_GetTick();
  if (last_ms != 0U && (uint32_t)(now - last_ms) < 20U) {
    return;
  }
  last_ms = now;

  uint8_t sent_pair1 = 0U;
  if (Joint_motor[0].Status == 0x00U) {
    CAN_cmd_joint1_Init();
    sent_pair1 = 1U;
  } else if (Joint_motor[0].Status != 0x01U) {
    CAN_cmd_joint1_enable();
    sent_pair1 = 1U;
  }

  if (Joint_motor[2].Status == 0x00U) {
    CAN_cmd_joint3_Init();
    sent_pair1 = 1U;
  } else if (Joint_motor[2].Status != 0x01U) {
    CAN_cmd_joint3_enable();
    sent_pair1 = 1U;
  }

  if (sent_pair1) {
    My_delay_us(200);
  }

  if (Joint_motor[1].Status == 0x00U) {
    CAN_cmd_joint2_Init();
  } else if (Joint_motor[1].Status != 0x01U) {
    CAN_cmd_joint2_enable();
  }

  if (Joint_motor[3].Status == 0x00U) {
    CAN_cmd_joint4_Init();
  } else if (Joint_motor[3].Status != 0x01U) {
    CAN_cmd_joint4_enable();
  }
}
