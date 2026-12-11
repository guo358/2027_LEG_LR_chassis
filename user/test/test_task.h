//
// Created by GZX on 2026/12/11.
//

#ifndef BALANCED_INFANTRY_TEST_TASK_H
#define BALANCED_INFANTRY_TEST_TASK_H

/*
 * 1: 仅运行右腿单腿测试，不创建底盘控制任务，并禁止 send_task 下发底盘关节力矩
 * 0: 正常运行底盘控制
 */
#ifndef ONE_LEG_TEST_ENABLE
#define ONE_LEG_TEST_ENABLE 1
#endif

#define ONE_LEG_TEST_START_DELAY_MS 300U
#define ONE_LEG_TEST_TASK_PERIOD_MS 1U

void test_task(void *argument);

#endif //BALANCED_INFANTRY_TEST_TASK_H
