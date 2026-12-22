/*!
 * @file    Task_Init.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   初始化任务头文件
 */

#ifndef __TASK_INIT__H__
#define __TASK_INIT__H__

#include "Define.h"

/**
* @brief 云台控制任务
*/
void Task_Gimbal(void *pvParameters);

/**
* @brief 看门狗轮询任务
*/
void Task_WatchDog(void *pvParameters);

/**
* @brief 射击任务
*/
void Task_Shoot(void *pvParameters);

/**
* @brief 裁判系统解包任务
*/
void Task_Referee(void *pvParameters);

/**
* @brief 视觉相关任务
*/
//void Task_IMU_Rx(void *pvParameters);

/**
* @brief 初始化任务
*/
void StartTask(void);

#endif
