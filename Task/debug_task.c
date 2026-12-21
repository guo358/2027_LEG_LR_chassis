//
// Created by GZX on 2026/12/6.
//

#include "debug_task.h"

#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "angle_test.h"
#include "motor_test.h"
#include "test_task.h"
#include "left_leg_calibration.h"
#include "CAN_receive.h"
#include "detect_task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

/**
 * @brief 通过 USB 虚拟串口发送单腿测试观测数据（VOFA+ FireWater）
 * @note  通道顺序：
 *        ch0: timestamp_ms
 *        ch1/q1_raw(0x001)，ch2/q2_raw(0x002)
 *        ch3/dq1_raw(0x001)，ch4/dq2_raw(0x002)
 *        ch5/online_0x001，ch6/online_0x002
 *        ch7/active_q1(OE/大腿/0x002)，ch8/active_q2(OB侧/0x001)
 *        ch9/active_q1_target，ch10/active_q2_target
 *        ch11/torque_0x001，ch12/torque_0x002
 *        ch13/wheel_x，ch14/wheel_y，ch15/L，ch16/theta
 *        ch17/model_status，ch18/inverse_status，ch19/setpoint_status（原有模式）
 *
 *        编码器正方向模式：
 *        timestamp,q_0x001,dq_0x001,q_0x002,dq_0x002,
 *        delta_0x001_from_CAD,delta_0x002_from_CAD,
 *        motion_sign_0x001,motion_sign_0x002,
 *        online_0x001,online_0x002,
 *        active_0x001_OB,active_0x002_OE,
 *        wheel_x,wheel_y,L,theta,
 *        model_status,L,theta,torque_0x001,torque_0x002,
 *        status_0x001,status_0x002,offline_0x001,offline_0x002
 *        Model fields use the existing calibration and may be invalid or stale.
 *
 */
void usb_debug_send_data(void)
{
    static char tx_buf[384];
    USBD_CDC_HandleTypeDef *cdc;
    int len = 0;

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

    /* 3. 输出当前单腿测试观测数据（VOFA+ FireWater） */
#if ONE_LEG_TEST_ENABLE
#if LEFT_LEG_CALIBRATION_ENABLE
    /* Left observer: timestamp, raw/speed 0x003/0x004, online flags,
     * reference/raw offsets, observed directions, reference-captured flag,
     * FK wheel x/y/L/theta and status.  All commanded torques are zero. */
    const left_leg_calibration_t *left = &left_leg_calibration;
    len = snprintf(tx_buf, sizeof(tx_buf),
                   "%lu,%.6f,%.6f,%.6f,%.6f,%.0f,%.0f,"
                   "%.6f,%.6f,%.6f,%.6f,%d,%d,%.0f,"
                   "%.6f,%.6f,%.6f,%.6f,%.0f\r\n",
                   (unsigned long)left->timestamp_ms,
                   left->raw_ahead_rad, left->raw_back_rad,
                   left->speed_ahead_rad_s, left->speed_back_rad_s,
                   (float)left->online_ahead, (float)left->online_back,
                   left->reference_ahead_rad, left->reference_back_rad,
                   left->offset_ahead_rad, left->offset_back_rad,
                   (int)left->direction_ahead, (int)left->direction_back,
                   (float)left->reference_captured,
                   left->wheel_x_m, left->wheel_y_m,
                   left->length_m, left->theta_rad,
                   (float)left->model_status);
#else
#if WHEEL_X_SWEEP_TEST_ENABLE || WHEEL_POSITION_TEST_ENABLE
    const motor_test_t *motor_test_measure = motor_test_get_measure_point();

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%lu,%.6f,%.6f,%.6f,%.6f,%.0f,%.0f,"
                   "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                   "%.6f,%.6f,%.6f,%.6f,%.0f,%.0f,%.0f\r\n",
                   (unsigned long)motor_test_measure->timestamp_ms,
                   motor_test_measure->q1,
                   motor_test_measure->q2,
                   motor_test_measure->dq1,
                   motor_test_measure->dq2,
                   (float)motor_test_measure->online_back,
                   (float)motor_test_measure->online_ahead,
                   motor_test_measure->active_q1,
                   motor_test_measure->active_q2,
                   motor_test_measure->active_q1_target,
                   motor_test_measure->active_q2_target,
                   motor_test_measure->torque_back,
                   motor_test_measure->torque_ahead,
                   motor_test_measure->wheel_x,
                   motor_test_measure->wheel_y,
                   motor_test_measure->length,
                   motor_test_measure->theta,
                   (float)motor_test_measure->model_status,
                   (float)motor_test_measure->inverse_status,
                   (float)motor_test_measure->setpoint_status);
#elif MANUAL_WHEEL_CCW_TEST_ENABLE || ENCODER_DIRECTION_TEST_ENABLE \
      || CAN_TORQUE_SIGN_TEST_ENABLE
    const angle_test_t *angle_test_measure = angle_test_get_measure_point();
    const Joint_Motor_t *back = get_joint_right_back_measure_point();
    const Joint_Motor_t *ahead = get_joint_right_ahead_measure_point();

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%lu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,"
                   "%.0f,%.0f,%.6f,%.6f,%.6f,%.6f,%.0f,%.6f,%.6f,%.6f,%.6f,%u,%u,%u,%u\r\n",
                   (unsigned long)angle_test_measure->timestamp_ms,
                   back->Position,
                   back->Speed,
                   ahead->Position,
                   ahead->Speed,
                   angle_test_measure->raw_delta_back,
                   angle_test_measure->raw_delta_ahead,
                   (int)angle_test_measure->raw_motion_sign_back,
                   (int)angle_test_measure->raw_motion_sign_ahead,
                   (float)angle_test_measure->online_back,
                   (float)angle_test_measure->online_ahead,
                   angle_test_measure->hip_q2,
                   angle_test_measure->hip_q1,
                   angle_test_measure->wheel_x,
                   angle_test_measure->wheel_y,
                   (float)angle_test_measure->model_status,
                   (float)angle_test_measure->L,
                   (float)angle_test_measure->phi0,
                   angle_test_measure->cmd_tor_back,
                   angle_test_measure->cmd_tor_ahead,
                   (unsigned)back->Status, (unsigned)ahead->Status,
                   (unsigned)toe_is_error(CHASSIS_MOTOR3_TOE),
                   (unsigned)toe_is_error(CHASSIS_MOTOR4_TOE));
#else
    const motor_test_t *motor_test_measure = motor_test_get_measure_point();

    len = snprintf(tx_buf,
                   sizeof(tx_buf),
                   "%lu,%.6f,%.6f,%.6f,%.6f,%.0f,%.0f,"
                   "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                   "%.6f,%.6f,%.6f,%.6f,%.0f,%.0f,%.0f\r\n",
                   (unsigned long)motor_test_measure->timestamp_ms,
                   motor_test_measure->q1,
                   motor_test_measure->q2,
                   motor_test_measure->dq1,
                   motor_test_measure->dq2,
                   (float)motor_test_measure->online_back,
                   (float)motor_test_measure->online_ahead,
                   motor_test_measure->active_q1,
                   motor_test_measure->active_q2,
                   motor_test_measure->active_q1_target,
                   motor_test_measure->active_q2_target,
                   motor_test_measure->torque_back,
                   motor_test_measure->torque_ahead,
                   motor_test_measure->wheel_x,
                   motor_test_measure->wheel_y,
                   motor_test_measure->length,
                   motor_test_measure->theta,
                   (float)motor_test_measure->model_status,
                   (float)motor_test_measure->inverse_status,
                   (float)motor_test_measure->setpoint_status);
#endif
#endif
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
