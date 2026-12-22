/*!
 * @file    Task_Init.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   初始化任务
 */

#include "Task_Init.h"

TaskHandle_t Task_Gimbal_Handle;
TaskHandle_t Task_WatchDog_Handle;
TaskHandle_t Task_Shoot_Handle;
TaskHandle_t Task_Referee_Handle;
TaskHandle_t Task_IMU_Rx_Handle;
TaskHandle_t Task_Ins_Handle;

/* 初始化任务 */
void StartTask()
{ 
	DWT_Init(168);
	INS_Init();
	
	/* 看门狗初始化 */
	WatchDog_Init(&remote_dog, 40);
	WatchDog_Init(&imu_dog, 40);
	WatchDog_Init(&referee_dog, 40);
	
	/* CAN1初始化 */
	HAL_CAN_Start(&hcan1);  
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
	CanFilter_Init(&hcan1);								
	
	/* 串口1（遥控器）初始化 */
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart1,(uint8_t*)remote_receive_data,18);
	
	/* 串口3（裁判系统）初始化 */
	__HAL_UART_ENABLE_IT(&huart3,UART_IT_IDLE);
	HAL_UART_Receive_DMA_double(&huart3, Usart3_Referee_buffer[0] ,Usart3_Referee_buffer[1], REFEREE_BUFFER_LEN);
	
    /* PWM初始化 */
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);   
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
	
	/* 创建任务 */
	xTaskCreate(Task_Gimbal,  "Task_Gimbal",  128, NULL, osPriorityNormal, &Task_Gimbal_Handle);
	xTaskCreate(Task_WatchDog,"Task_WatchDog",128, NULL, osPriorityNormal, &Task_WatchDog_Handle);
	xTaskCreate(Task_Shoot,   "Task_Shoot",   128, NULL, osPriorityNormal, &Task_Shoot_Handle);	
	xTaskCreate(Task_Referee, "Task_Referee", 128, NULL, osPriorityNormal, &Task_Referee_Handle);
	xTaskCreate(Task_IMU_Rx, "Task_IMU_Rx_Handle", 128, NULL, osPriorityNormal, &Task_IMU_Rx_Handle);
	xTaskCreate(Task_Ins, "Task_Ins_Handle", 128, NULL, osPriorityNormal, &Task_Ins_Handle);				
}

