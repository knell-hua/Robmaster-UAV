/*!
 * @file    Define.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   定义和函数头文件
 */

#ifndef __DEFINE_H__
#define __DEFINE_H__

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "CANDrive.h"
#include "PID.h"
#include "remote.h"
#include <motor.h>
#include "usart.h"
#include <WatchDog.h>
#include "tim.h"
#include "semphr.h"
#include "CRC.h"
#include "Referee_unpack.h"
#include "RMQueue.h"
#include "DMA_double_buffer.h"
#include "kalman.h"
#include "math.h"
#include "VCOMCOMM.h"
#include "Task_Vision.h"
#include "ins_task.h"
//#include "IMU.h"
#include "FeedForward.h"
#include "Aim.h"


#define YAW   		    0		// Yaw轴，6020
#define PITCH 		    1 		// Pitch轴，6020
#define PIN   		    0		// 拨弹盘，2006
#define RUB_LEFT		1
#define RUB_RIGHT		2
#define Yaw_Anglemax    5000	// Yaw轴最大角度
#define Yaw_Anglemin    3000    // Yaw轴最小角度
#define Pitch_Anglemax  7500 	// Pitch轴最大角度
#define Pitch_Anglemin  6500 	// Pitch轴最小角度
#define Yaw_Mid 	   4236	// Yaw轴归中角度
#define Pitch_Mid 	    6405	// Pitch轴归中角度
#define IMU_Yaw_Max     25
#define IMU_Yaw_Min    -20 
#define IMU_Pitch_Max   25
#define IMU_Pitch_Min  -20
#define IMU_Usart2_Len IMU_LEN + 1

/**@brief 求绝对值 */
#define ABS(x) ((x) > 0 ? (x) : (-(x)))
#define LIMIT_MAX_MIN(x, max, min)	(((x) <= (min)) ? (min):(((x) >= (max)) ? (max) : (x)))  


//extern Aim_Rx_info Aim_Rx_infopack;

/* 自瞄状态 */
typedef enum{
	AIM_STOP = 0,     //!< @brief   关闭自瞄
	AIM_AID  = 1,     //!< @brief   自瞄不自动射击
	AIM_AUTO = 2,     //!< @brief   自瞄+自动射击
    AIM_SHOOT = 3,    //!< @brief   不自瞄，只自动射击（定点打前哨）
} eAimAction;
extern eAimAction AimAction;

/*设备状态 */
typedef enum{
	Device_Offline = 0,     //!< @brief 设备离线
	Device_Online  = 1,	    //!< @brief 设备在线
	Device_Error   = 2	    //!< @brief 设备错误
} eDeviceState;
extern eDeviceState PC_State, IMU_State, Remote_State, Referee_State;

/* 射击模式 */
typedef enum{
	SHOOT_STOP = 0,	        //!< @brief  停止发射（摩擦轮、拨弹盘停止）
	SHOOT_READY = 1,        //!< @brief  准备发射（摩擦轮启动）
	SHOOT_NORMAL = 2,       //!< @brief  单发(拨弹盘转动一个弹丸位置)
	SHOOT_RUNNING = 3,      //!< @brief  速射
    SHOOT_STUCKING = 4,     //!< @brief  卡弹退弹中
} eShootAction;
extern eShootAction ShootAction;




extern uint8_t IMU_Receive_Data[11];
extern DMA_HandleTypeDef hdma_usart1_rx;

/* 标志位 */
extern uint8_t gimbal_mid_flag;
extern uint8_t rx_ct_flag;
extern uint8_t shoot_flag;
extern uint8_t shoot_check_flag;
extern uint8_t pin_back_flag;
extern uint8_t mouse_flag;
extern uint8_t rub_wheel_flag;

/* CAN */
extern int16_t can1_send_data[4];
extern int16_t can2_send_data[4];
extern uint8_t can1_receive_data[8];
extern uint8_t can2_receive_data[8];
extern CAN_RxHeaderTypeDef header;

/* 看门狗 */
extern WatchDog_TypeDef remote_dog;
extern WatchDog_TypeDef imu_dog;
extern WatchDog_TypeDef referee_dog;
extern WatchDog_TypeDef pc_dog;

/* 遥控器接收 */
extern uint8_t remote_receive_data[18];
extern DMA_HandleTypeDef hdma_usart3_rx;

/* IMU */
extern uint8_t imu_receive_data[11];
extern float imu_yaw_init, imu_pitch_init;
extern DMA_HandleTypeDef hdma_usart2_rx;

/* 云台 */
extern float remote_yaw_target, remote_pitch_target;
extern float expect_pitchinit,  expect_yawinit;
extern float imu_yaw_target,    imu_pitch_target;
extern float aim_yaw_target,	  aim_pitch_target;
extern float rub_left_target, 	  rub_right_target;
extern float remote_yaw_init,	  remote_pitch_init;

/* 斜坡 */
extern int ramp_yaw;
extern int ramp_pitch;
extern int ramp_yaw_imu;
extern int ramp_pitch_imu;
extern int ramp_yaw_machine;

/* 云台控制PID */
extern PID 		Pitch_Speed_PID;
extern PID_Smis Pitch_Place_PID;
extern PID 		Yaw_Speed_PID;
extern PID_Smis Yaw_Place_PID;

extern PID_Smis IMU_Pitch_Place_PID;		
extern PID 		IMU_Pitch_Speed_PID;
extern PID_Smis IMU_Yaw_Place_PID;		
extern PID 		IMU_Yaw_Speed_PID;

/* 云台归中PID */
extern PID 		Pitch_Speed_PID_Mid;
extern PID_Smis Pitch_Place_PID_Mid;
extern PID 		Yaw_Speed_PID_Mid;
extern PID_Smis Yaw_Place_PID_Mid;

/* 拨弹盘PID */
extern PID 		Pin_Speed_Pid;

/* 摩擦轮PID */
extern PID		Rub_Left_Speed_PID;
extern PID		Rub_Right_Speed_PID;

/* 拨弹盘 */
extern int16_t Pin_Target;      
extern int16_t Pin_Back_Speed;  
extern uint8_t Stuck_time;
extern uint8_t Pin_Back_Time;

/* 遥控器开启检测 */
extern int cnt;
extern int Cnt;

/* 电机数据结构体 */
extern GM6020_TypeDef yaw_data, pitch_data;
extern M2006_TypeDef pin_data;
extern RM3508_TypeDef rub_left_data, rub_right_data;

/* 裁判系统结构体 */
extern RMQueue_Handle Referee_queue;

//定义2个串口缓冲区当做DMA双缓冲区
extern uint8_t Usart3_Referee_buffer[2][REFEREE_BUFFER_LEN];
extern uint8_t IMU_flag;

/* 任务句柄 */
extern TaskHandle_t Task_Gimbal_Handle;
extern TaskHandle_t Task_WatchDog_Handle;
extern TaskHandle_t Task_Shoot_Handle;
extern TaskHandle_t Task_IMU_Rx_Handle;


/**@brief 摩擦轮关闭*/
void Shoot_Close(void);

/**@brief 拨弹盘关闭*/
void Pin_Close(void);

/**@brief 云台关闭*/
void Gimbal_Close(void);

/**@brief 键鼠模式*/
void MouseKeyControlProcess(Mouse *mouse, Key_t key, Key_t Lastkey);

/**@brief 急停模式*/
void STOPControlProcess(void);

/**@brief 斜坡函数*/
int16_t RAMP_int16(int16_t target, int16_t now, int16_t ramp);

#endif

