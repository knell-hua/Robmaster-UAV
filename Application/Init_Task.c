#include "BMI088driver.h"
#include "bsp_dwt.h"
#include "spi.h"
#include "Task_Init.h"

TaskHandle_t Task_Gimbal_Handle;
TaskHandle_t Task_WatchDog_Handle;
TaskHandle_t Task_Shoot_Handle;
TaskHandle_t Task_Referee_Handle;
//TaskHandle_t Task_IMU_Rx_Handle;

void Init_Task(){
    taskENTER_CRITICAL(); // 进入临界区
	
	FeedForwardInit();
	
	/* CAN1初始化 */
	HAL_CAN_Start(&hcan1);  
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
	CanFilter_Init(&hcan1);			

	/* CAN2初始化 */
	HAL_CAN_Start(&hcan2);  
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
	CanFilter_Init(&hcan2);		
	
	/* 串口3（遥控器）初始化 */
	__HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart3, (uint8_t*)remote_receive_data, 18);

	/* 串口1（imu）初始化 */
	// __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
	// HAL_UART_Receive_DMA(&huart1, (uint8_t*)IMU_Receive_Data,IMU_Usart2_Len);
		
//	/* 串口3（裁判系统）初始化 */
//	__HAL_UART_ENABLE_IT(&huart3,UART_IT_IDLE);
//	HAL_UART_Receive_DMA_double(&huart3, Usart3_Referee_buffer[0] ,Usart3_Referee_buffer[1], REFEREE_BUFFER_LEN);

	/* 看门狗初始化 */
	WatchDog_Init(&remote_dog, 40);
	WatchDog_Init(&imu_dog, 40);
	WatchDog_Init(&referee_dog, 40);
    WatchDog_Init(&pc_dog, 40);
	
	/* 定时器初始化tim3 1000hz */
    HAL_TIM_Base_Start_IT(&htim3); 
		
	/* 创建任务 */
	xTaskCreate(Task_Gimbal,  "Task_Gimbal",  256, NULL, 4, &Task_Gimbal_Handle);
	xTaskCreate(Task_WatchDog,"Task_WatchDog",256, NULL, 7, &Task_WatchDog_Handle);
	xTaskCreate(Task_Shoot,   "Task_Shoot",   256, NULL, 4, &Task_Shoot_Handle);	
	xTaskCreate(Task_Referee, "Task_Referee", 256, NULL, 4, &Task_Referee_Handle);
//	xTaskCreate(Task_IMU_Rx, "Task_IMU_Rx_Handle", 256, NULL, 4, &Task_IMU_Rx_Handle);
	
	taskEXIT_CRITICAL(); // 退出临界区 
    vTaskDelete(NULL);   // 删除开始空闲任务	
}

