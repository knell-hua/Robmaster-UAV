#include "Task_Referee.h"

//裁判系统解包任务（或者直接用定时器触发）
void Task_Referee(void *pvParameters)
{
    static portTickType currentTime;
    for (;;)
    {
        currentTime = xTaskGetTickCount(); // 当前系统时间

        unpack_referee_system_data(&Referee_queue);

        vTaskDelayUntil(&currentTime, 2);
    }
}

