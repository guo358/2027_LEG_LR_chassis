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
    USBD_CDC_HandleTypeDef *cdc;
    int len;

    /* 1. USB CDC 尚未初始化完成（类数据句柄为空）时直接返回 */
    if (hUsbDeviceHS.pClassData == NULL)
    {
        return;
    }

    /* 2. CDC 异步使用同一缓冲区，上一帧未发完则丢弃本帧，防止覆盖发送缓冲 */
    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    if (cdc->TxState != 0U)
    {
        return;
    }

    /* 3. 电机指针尚未初始化完成时回退为 0.0f，保证虚拟串口持续有数据输出 */
    float j_la_tor = (chassis_move.Joint_Left_Ahead.chassis_motor_measure != NULL)
                         ? chassis_move.Joint_Left_Ahead.chassis_motor_measure->Torque
                         : 0.0f;
    float j_lb_tor = (chassis_move.Joint_Left_Back.chassis_motor_measure != NULL)
                         ? chassis_move.Joint_Left_Back.chassis_motor_measure->Torque
                         : 0.0f;
    float j_ra_tor = (chassis_move.Joint_Right_Ahead.chassis_motor_measure != NULL)
                         ? chassis_move.Joint_Right_Ahead.chassis_motor_measure->Torque
                         : 0.0f;
    float j_rb_tor = (chassis_move.Joint_Right_Back.chassis_motor_measure != NULL)
                         ? chassis_move.Joint_Right_Back.chassis_motor_measure->Torque
                         : 0.0f;

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.0f,%.0f\r\n",
                   j_la_tor,
                   j_lb_tor,
                   j_ra_tor,
                   j_rb_tor,
                   chassis_move.Right_Leg.Tp,
                   chassis_move.Left_Leg.Tp,
                   chassis_move.Right_Leg.leg_d_phi0,
                   chassis_move.Left_Leg.leg_d_phi0,
                   chassis_move.Right_Leg.leg_phi0,
                   (float)chassis_move.chassis_climb_stage,
                   (float)chassis_move.ClimbFlag);

    if (len > 0 && len < (int)sizeof(tx_buf))
    {
        (void)CDC_Transmit_HS((uint8_t *)tx_buf, (uint16_t)len);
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
