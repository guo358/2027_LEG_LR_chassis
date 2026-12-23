#include "test_task.h"
#include "rtt/chassis_rtt.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Small_Stool_test/small_stool.h"

void test_task(void *argument)
{
    (void)argument;
    for (;;) {
        small_stool_update();
        chassis_rtt_poll();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
