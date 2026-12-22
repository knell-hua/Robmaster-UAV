/*!
 * @file    Task_WatchDog.h
 * @author  杨文岐  
 * @date    2024.3.19
 * @brief   看门狗轮询任务头文件
 */

#ifndef __TASK_INIT__H__
#define __TASK_INIT__H__

#include "Define.h"

extern SPI_HandleTypeDef hspi1;

/**
* @brief 喂狗回调函数
*/
void FeedDog_CallBack(WatchDogp handle);

/**
* @brief 看门狗回调函数
*/
void WatchDog_CallBack(WatchDogp handle);

#endif
