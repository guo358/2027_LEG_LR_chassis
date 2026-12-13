//
// Created by GZX on 2026/12/6.
//

#include "debug_task.h"

#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "angle_test.h"
#include "test_task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

/**
 * @brief 通过 USB 虚拟串口发送右腿单腿标定与 VMC 测试数据（VOFA+ FireWater 协议）
 * @note  标定模式通道顺序：
 *        ch0: raw_pos_back, ch1: raw_pos_ahead,
 *        ch2: hip_q1, ch3: hip_q2,
 *        ch4: wheel_x, ch5: wheel_y,
 *        ch6: L, ch7: phi0,
 *        ch8: d_L, ch9: d_phi0,
 *        ch10: model_status, ch11: model_valid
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

    /* 3. 输出右腿单腿标定与 VMC 解算数据 */
#if ONE_LEG_TEST_ENABLE
    const angle_test_t *angle_test_measure = angle_test_get_measure_point();

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
                   angle_test_measure->raw_pos_back,
                   angle_test_measure->raw_pos_ahead,
                   angle_test_measure->hip_q1,
                   angle_test_measure->hip_q2,
                   angle_test_measure->wheel_x,
                   angle_test_measure->wheel_y,
                   (float)angle_test_measure->L,
                   (float)angle_test_measure->phi0,
                   (float)angle_test_measure->d_L,
                   (float)angle_test_measure->d_phi0,
                   (float)angle_test_measure->model_status,
                   (float)angle_test_measure->model_valid);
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
