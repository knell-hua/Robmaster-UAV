/*!
 * @file    Task_WatchDog.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   看门狗轮询任务
 */

#include "Task_WatchDog.h"
#include "ins_task.h"

void Task_WatchDog(void *pvParameters)
{
	portTickType xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
	for(;;)
	{
		/* 看门狗轮询 */
		WatchDog_Polling();

		/* 断控保护 */
		if(Remote_State == Device_Offline)	
		{
			/* 将任务挂起 */
   			osThreadSuspend(Task_Gimbal_Handle); 
			osThreadSuspend(Task_Shoot_Handle);
			
			Gimbal_Close();// 关闭云台
			Shoot_Close(); // 关闭摩擦轮
			Pin_Close();   // 关闭拨弹盘
			
			gimbal_mid_flag = 0;
			shoot_check_flag = 0;
		}
		else
		{
			/* 恢复任务 */
			osThreadResume(Task_Gimbal_Handle); 
			osThreadResume(Task_Shoot_Handle);		
		}
		vTaskDelayUntil(&xLastWakeTime,1);
	}
}

/* 喂狗回调函数 */
void FeedDog_CallBack(WatchDogp handle)
{
	if(IS_Dog(handle, remote_dog))	
		Remote_State = Device_Online;
	if(IS_Dog(handle, referee_dog))	
		Referee_State = Device_Online;
	if(IS_Dog(handle, imu_dog))	
		IMU_State = Device_Online;
	if(IS_Dog(handle, pc_dog))	
		PC_State = Device_Online;	
}

/* 看门狗回调函数 */
void WatchDog_CallBack(WatchDogp handle)
{
	if(IS_Dog(handle, remote_dog))
		Remote_State = Device_Offline;
	if(IS_Dog(handle, referee_dog))
		Referee_State = Device_Offline;
	if(IS_Dog(handle, imu_dog))
		IMU_State = Device_Offline;
	if(IS_Dog(handle, pc_dog))
		PC_State = Device_Offline;		
}

