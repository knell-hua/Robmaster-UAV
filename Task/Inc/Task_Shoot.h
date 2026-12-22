/*!
 * @file    Task_Shoot.h
 * @author  杨文岐  
 * @date    2024.3.19
 * @brief   射击任务头文件
 */

#ifndef __TASK_INIT__H__
#define __TASK_INIT__H__

#include "Define.h"

/* 遥控模式 */
static void Remote_Mode(void);

/* 键鼠模式 */
static void MouseKey_Mode(void);

/* 急停模式 */
static void Stop_Mode(void);

/**
* @brief 检查函数，用于遥控器模式，避免出现遥控器刚开启由于S1可能处于1或3位置导致直接开始打弹,
*		 效果为
*/
static void Check(void);

/**
* @brief 摩擦轮开
*/
static void Shoot_Start(void);

/**
* @brief 拨弹盘开
*/
static void Pin_Start(void);

/**
* @brief 退弹
*/
static void Pin_Back(void);

#endif
