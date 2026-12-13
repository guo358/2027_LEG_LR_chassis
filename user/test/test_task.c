//
// Created by GZX on 2026/12/11.
//

#include "test_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "angle_test.h"
#include "motor_test.h"

/**
 * @brief 右腿单腿任务：先更新标定观测，再执行低速起立与保持
 */
void test_task(void *argument)
{
    (void)argument;

#if ONE_LEG_TEST_ENABLE
    /* 等待电机、CAN 和 USB 初始化完成 */
    vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_START_DELAY_MS));
    angle_test_init();
    motor_test_init();

    for (;;)
    {
        /* 角度模块只更新观测；在线时由 motor_test 唯一发送关节力矩。 */
        (void)angle_test_update();
        motor_test_step();
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_TASK_PERIOD_MS));
    }
#else
    /* 未创建测试线程时仍保持一个安全的 FreeRTOS 任务出口 */
    vTaskDelete(NULL);
#endif
}
