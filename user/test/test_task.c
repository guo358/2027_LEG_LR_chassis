//
// Created by GZX on 2026/12/11.
//

#include "test_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "one_leg.h"

/**
 * @brief 单腿测试任务，周期性调用右腿单腿测试入口
 */
void test_task(void *argument)
{
    (void)argument;

#if ONE_LEG_TEST_ENABLE
    /* 等待电机、CAN 和 USB 初始化完成 */
    vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_START_DELAY_MS));

    for (;;)
    {
        one_leg_right_test_task();
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_TASK_PERIOD_MS));
    }
#else
    /* 未创建测试线程时仍保持一个安全的 FreeRTOS 任务出口 */
    vTaskDelete(NULL);
#endif
}
