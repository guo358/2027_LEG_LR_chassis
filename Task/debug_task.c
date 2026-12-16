//
// Created by GZX on 2026/12/6.
//

#include "debug_task.h"

#include <math.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "motor_test.h"
#include "test_task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

/**
 * @brief 通过 USB 虚拟串口发送虚拟腿长测试数据（VOFA+ FireWater 协议）
 * @note  测试通道顺序：
 *        ch0: state，ch1: online，ch2/q1，ch3/q2，
 *        ch4/q1_set，ch5/q2_set，ch6/torque_back，ch7/torque_ahead，
 *        ch8/wheel_x，ch9/wheel_y，ch10/L，ch11/theta_actual，
 *        ch12/theta_target，ch13/theta_error，ch14/model_status，
 *        ch15/model_valid，ch16/stand_complete
 *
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

    /* 3. 输出虚拟腿长测试数据（VOFA+ FireWater） */
#if ONE_LEG_TEST_ENABLE
    const motor_test_t *motor_test_measure = motor_test_get_measure_point();
    const float theta_error = atan2f(
        sinf(motor_test_measure->theta - MOTOR_TEST_TARGET_THETA_RAD),
        cosf(motor_test_measure->theta - MOTOR_TEST_TARGET_THETA_RAD));

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%.0f,%.0f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                   "%.4f,%.4f,%.4f,%.4f,%.0f,%.0f,%.0f\r\n",
                   (float)motor_test_measure->state,
                   (float)motor_test_measure->online,
                   motor_test_measure->q1,
                   motor_test_measure->q2,
                   motor_test_measure->q1_set,
                   motor_test_measure->q2_set,
                   motor_test_measure->torque_back,
                   motor_test_measure->torque_ahead,
                   motor_test_measure->wheel_x,
                   motor_test_measure->wheel_y,
                   motor_test_measure->length,
                   motor_test_measure->theta,
                   MOTOR_TEST_TARGET_THETA_RAD,
                   theta_error,
                   (float)motor_test_measure->model_status,
                   (float)motor_test_measure->model_valid,
                   (float)motor_test_measure->stand_complete);
#endif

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
    vTaskDelay(200);

    for (;;)
    {
        usb_debug_send_data();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
