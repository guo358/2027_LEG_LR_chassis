//
// Created by GZX on 2026/12/6.
//

#include "debug_task.h"

#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "chassis_task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern chassis_move_t chassis_move;
extern USBD_HandleTypeDef hUsbDeviceHS;

/**
 * @brief 通过 USB 虚拟串口发送调试数据（VOFA+ FireWater 协议）
 */
void usb_debug_send_data(void)
{
    static char tx_buf[256];
    int len;

    /* 确保 USB 已枚举完成且类句柄有效，避免空指针访问 */
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceHS.pClassData == NULL)
    {
        return;
    }

    /* 等待底盘电机反馈指针初始化完成 */
    if (chassis_move.Joint_Left_Ahead.chassis_motor_measure == NULL ||
        chassis_move.Joint_Left_Back.chassis_motor_measure == NULL ||
        chassis_move.Joint_Right_Ahead.chassis_motor_measure == NULL ||
        chassis_move.Joint_Right_Back.chassis_motor_measure == NULL)
    {
        return;
    }

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.0f,%.0f\n",
                   chassis_move.Joint_Left_Ahead.chassis_motor_measure->Torque,
                   chassis_move.Joint_Left_Back.chassis_motor_measure->Torque,
                   chassis_move.Joint_Right_Ahead.chassis_motor_measure->Torque,
                   chassis_move.Joint_Right_Back.chassis_motor_measure->Torque,
                   chassis_move.Right_Leg.Tp,
                   chassis_move.Left_Leg.Tp,
                   chassis_move.Right_Leg.leg_d_phi0,
                   chassis_move.Left_Leg.leg_d_phi0,
                   chassis_move.Right_Leg.leg_phi0,
                   (float)chassis_move.chassis_climb_stage,
                   (float)chassis_move.ClimbFlag);

    if (len > 0 && len < (int)sizeof(tx_buf))
    {
        CDC_Transmit_HS((uint8_t *)tx_buf, (uint16_t)len);
    }
}

/**
 * @brief 重写 freertos.c 中的 __weak usbsend_task，周期性通过虚拟串口发送调试数据
 */
void usbsend_task(void *argument)
{
    (void)argument;
    vTaskDelay(CHASSIS_TASK_INIT_TIME);

    for (;;)
    {
        usb_debug_send_data();
        vTaskDelay(1);
    }
}
