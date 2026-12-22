/*!
 * @file    Task_Gimbal.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   云台控制任务头文件
 */

#ifndef __TASK_GIMBAL_H__
#define __TASK_GIMBAL_H__

#include "Define.h"

static void Remote_Mode(void);

/* 键鼠模式 */
static void MouseKey_Mode(void);

/* 急停模式 */
static void Stop_Mode(void);

/**
* @brief 云台归中
*/
static void Gimbal_Init(void);

/**
* @brief 云台运动
*/
static void Gimbal_Move(void);

extern struct GM6020 pitch;  

#endif
