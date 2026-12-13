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

    /* 3. 输出右腿单腿标定与 VMC 解算数据（VOFA+ FireWater：12通道，逗号分隔 + \r\n） */
#if ONE_LEG_TEST_ENABLE
    // 获取角度标定观测点，读取原始位置与 RM26 模型解算结果
    const angle_test_t *angle_test_measure = angle_test_get_measure_point();

    // 组装一帧 FireWater 数据：原始位置 -> 髋输入角 -> 轮心坐标 -> 腿长/摆角及其速率 -> 模型状态
    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
                   angle_test_measure->raw_pos_back,             // ch0 右后电机原始位置
                   angle_test_measure->raw_pos_ahead,            // ch1 右前电机原始位置
                   angle_test_measure->hip_q1,                   // ch2 右后髋输入角 q1
                   angle_test_measure->hip_q2,                   // ch3 右前髋输入角 q2
                   angle_test_measure->wheel_x,                  // ch4 轮心相对髋轴 x 坐标
                   angle_test_measure->wheel_y,                  // ch5 轮心相对髋轴 y 坐标
                   (float)angle_test_measure->L,                 // ch6 虚拟腿长
                   (float)angle_test_measure->phi0,              // ch7 虚拟摆角
                   (float)angle_test_measure->d_L,               // ch8 腿长变化率
                   (float)angle_test_measure->d_phi0,            // ch9 摆角角速度
                   (float)angle_test_measure->model_status,      // ch10 RM26 模型状态码(负数=错误)
                   (float)angle_test_measure->model_valid);      // ch11 模型求解是否成功(1=成功)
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