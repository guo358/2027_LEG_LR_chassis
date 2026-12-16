//
// Created by GZX on 2026/12/11.
//

#include "test_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "motor_test.h"

/**
 * @brief 右腿单腿任务：执行20 cm目标高度的虚拟腿长闭环测试
 */
void test_task(void *argument)
{
    (void)argument;

#if ONE_LEG_TEST_ENABLE
    /* 等待电机、CAN 和 USB 初始化完成 */
    vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_START_DELAY_MS));
    motor_test_init();

    for (;;)
    {
        /* 执行虚拟腿长算法测试，目标轮心高度为20 cm。 */
        motor_test_virtual_leg_length_step();
        vTaskDelay(pdMS_TO_TICKS(ONE_LEG_TEST_TASK_PERIOD_MS));
    }
#else
    /* 未创建测试线程时仍保持一个安全的 FreeRTOS 任务出口 */
    vTaskDelete(NULL);
#endif
}
