//
// Created by GZX on 2026/12/11.
//

#include "test_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "CAN_receive.h"
#include "angle_test.h"
#include "motor_test.h"
#include "right_joint_enable.h"
#include "left_leg_calibration.h"

volatile UBaseType_t test_task_stack_remaining_words;

#define ONE_LEG_TEST_MOTOR_RECOVERY_MAX_ATTEMPTS  5U
#define ONE_LEG_TEST_MOTOR_COMMAND_GAP_MS        20U
#define ONE_LEG_TEST_MOTOR_RECOVERY_WAIT_MS       50U

static uint8_t test_task_right_motors_enabled(void)
{
    const Joint_Motor_t *right_back = get_joint_right_back_measure_point();
    const Joint_Motor_t *right_ahead = get_joint_right_ahead_measure_point();

    return (uint8_t)(right_back != NULL && right_ahead != NULL
                     && right_back->Status == 1U
                     && right_ahead->Status == 1U);
}

static uint8_t test_task_recover_right_motors(void)
{
    uint8_t attempt;

    for (attempt = 0U;
         attempt < ONE_LEG_TEST_MOTOR_RECOVERY_MAX_ATTEMPTS;
         ++attempt)
    {
        if (test_task_right_motors_enabled())
        {
            return 1U;
        }

        /* 0xFC: initialize the motor state, then allow time for feedback. */
        RightJoint_SendInit(0x001U);
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_COMMAND_GAP_MS));
        RightJoint_SendInit(0x002U);
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_RECOVERY_WAIT_MS));

        /* 0xFB: re-enable after the initialization feedback window. */
        if (!test_task_right_motors_enabled())
        {
            RightJoint_SendEnable(0x001U);
            vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_COMMAND_GAP_MS));
            RightJoint_SendEnable(0x002U);
        }
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_RECOVERY_WAIT_MS));

        if (test_task_right_motors_enabled())
        {
            return 1U;
        }
    }

    return 0U;
}

#if LEFT_LEG_CALIBRATION_ENABLE
static uint8_t test_task_left_motors_enabled(void)
{
    const Joint_Motor_t *ahead = get_joint_left_ahead_measure_point();
    const Joint_Motor_t *back = get_joint_left_back_measure_point();
    return (uint8_t)(ahead != NULL && back != NULL
                     && ahead->Status == 1U && back->Status == 1U);
}

static uint8_t test_task_recover_left_motors(void)
{
    uint8_t attempt;
    for (attempt = 0U; attempt < ONE_LEG_TEST_MOTOR_RECOVERY_MAX_ATTEMPTS;
         ++attempt) {
        if (test_task_left_motors_enabled()) return 1U;
        left_leg_calibration_send_init(0x003U);
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_COMMAND_GAP_MS));
        left_leg_calibration_send_init(0x004U);
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_RECOVERY_WAIT_MS));
        if (!test_task_left_motors_enabled()) {
            left_leg_calibration_send_enable(0x003U);
            vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_COMMAND_GAP_MS));
            left_leg_calibration_send_enable(0x004U);
        }
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_MOTOR_RECOVERY_WAIT_MS));
        if (test_task_left_motors_enabled()) return 1U;
    }
    return 0U;
}
#endif

/**
 * @brief 右腿单腿任务：零力矩观测两路编码器和闭链模型
 */
void test_task(void *argument)
{
    (void)argument;
#if ONE_LEG_TEST_ENABLE
    TickType_t last_stack_check = xTaskGetTickCount();
    /* 等待电机、CAN 和 USB 初始化完成 */
    vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_START_DELAY_MS));
    /* 8009P startup recovery: FC -> feedback wait -> FB, with finite retries. */
#if LEFT_LEG_CALIBRATION_ENABLE
    left_leg_calibration_init();
    (void)test_task_recover_left_motors();
#else
    (void)test_task_recover_right_motors();
#if WHEEL_X_SWEEP_TEST_ENABLE || WHEEL_POSITION_TEST_ENABLE
    motor_test_init();
#elif MANUAL_WHEEL_CCW_TEST_ENABLE || CAN_TORQUE_SIGN_TEST_ENABLE \
      || ENCODER_DIRECTION_TEST_ENABLE
    angle_test_init();
#else
    motor_test_init();
#endif
#endif

    for (;;)
    {
#if LEFT_LEG_CALIBRATION_ENABLE
        left_leg_calibration_step();
#else
#if WHEEL_X_SWEEP_TEST_ENABLE
        /* 平滑扫掠：y=+0.15 m，x=-0.10 -> +0.10 -> -0.10 m，周期约10 s。 */
        motor_test_wheel_x_sweep_step();
#elif WHEEL_POSITION_TEST_ENABLE
        /* 解析逆解 + 保守关节PD：右轮目标控制坐标 x=0.10 m, y=0.15 m。 */
        motor_test_wheel_position_step(
            WHEEL_POSITION_TEST_TARGET_X_M,
            WHEEL_POSITION_TEST_TARGET_Y_M);
#elif MANUAL_WHEEL_CCW_TEST_ENABLE
        /* 零力矩手动轮心方向测试：只更新反馈和模型输出。 */
        angle_test_manual_wheel_ccw_step();
#elif CAN_TORQUE_SIGN_TEST_ENABLE
        /* 高风险测试：两路关节同时直接发送+1.0 Nm CAN力矩。 */
        angle_test_can_torque_sign_step();
#elif ENCODER_DIRECTION_TEST_ENABLE
        /* 仅发送零力矩，记录两路原始编码器的增减方向。 */
        angle_test_encoder_direction_step();
#else
        /* 仅发送零力矩，记录 0x001/0x002 原始反馈和模型状态。 */
        motor_test_zero_torque_step();
#endif
#endif
        if ((xTaskGetTickCount() - last_stack_check) >= pdMS_TO_TICKS(1000U)) {
            test_task_stack_remaining_words = uxTaskGetStackHighWaterMark(NULL);
            last_stack_check = xTaskGetTickCount();
        }
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_TASK_PERIOD_MS));
    }
#else
    /* 未创建测试线程时仍保持一个安全的 FreeRTOS 任务出口 */
    vTaskDelete(NULL);
#endif
}
