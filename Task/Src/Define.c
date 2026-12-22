/*!
 * @file    Define.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   定义和函数
 */

#include "Define.h"

/* 标志位 */
uint8_t gimbal_mid_flag  		= 0;	  		 // 云台归中标志位
uint8_t rx_ct_flag       		= 0;		     // 遥控器S2，1 3 2 分别代表S2的上 中 下
uint8_t shoot_check_flag 		= 0;	  		 // 射击检测标志位
uint8_t shoot_flag 		 		= 0;			 // 遥控器S1，1 3 2 分别代表S2的上 中 下
uint8_t pin_back_flag 	 		= 0;		 	 // 退弹标志位
uint8_t mouse_flag				= 0;			 // 鼠标状态
uint8_t rub_wheel_flag			= 0;			 // 键鼠下摩擦轮状态

/* CAN */
int16_t can1_send_data[4]    	= {0};  		 // 云台电机发送数据
int16_t can2_send_data[4]   	= {0};			 // 拨弹盘电机发送数据
uint8_t can1_receive_data[8]    = {0};			 // 电机接收数据
uint8_t can2_receive_data[8]    = {0};	
CAN_RxHeaderTypeDef header;

/* 看门狗 */
WatchDog_TypeDef remote_dog;
WatchDog_TypeDef imu_dog;
WatchDog_TypeDef referee_dog;
WatchDog_TypeDef pc_dog;

/* 遥控器 */
uint8_t remote_receive_data[18] = {0};			 // 遥控器接收数组

/* 陀螺仪 */
uint8_t imu_receive_data[11]    = {0};			 // 陀螺仪接收数组
float imu_yaw_init, imu_pitch_init;

/* 期望 */
float expect_pitchinit,   expect_yawinit;   	 // 归中期望 
float remote_yaw_target,  remote_pitch_target;   // 机械模式下期望
float remote_yaw_init,	  remote_pitch_init;
float imu_yaw_target,     imu_pitch_target;		 // 陀螺仪模式下期望
float aim_yaw_target,	  aim_pitch_target;
float rub_left_target = -7000, 	  rub_right_target = 7000;

/* 斜坡值 */
int ramp_yaw   = 500;
int ramp_pitch = 500;
int ramp_yaw_imu = 45;
int ramp_pitch_imu = 45;
int ramp_yaw_machine = 45;

/* 云台控制PID */
PID_Smis Pitch_Place_PID 	 = { .Kp=30, .Ki=0.06, .Kd=0, .limit=50000 };
PID 	 Pitch_Speed_PID     = { .Kp=2,  .Ki=0, .Kd=0, .limit=20000 };
PID_Smis Yaw_Place_PID   	 = { .Kp=1,  .Ki=0, .Kd=0, .limit=10000 };
PID 	 Yaw_Speed_PID       = { .Kp=40,  .Ki=0, .Kd=0, .limit=20000 };

PID_Smis IMU_Pitch_Place_PID = { .Kp=-200, .Ki=-0.03, .Kd=25, .limit=5000 };
PID 	 IMU_Pitch_Speed_PID = { .Kp=12,  .Ki=0.1, .Kd=60, .limit=20000 };
PID_Smis IMU_Yaw_Place_PID   = { .Kp=-50, .Ki=0, .Kd=100, .limit=1000 };
PID 	 IMU_Yaw_Speed_PID   = { .Kp=30,  .Ki=0, .Kd=0, .limit=20000 };

/* 云台归中PID */
PID_Smis Pitch_Place_PID_Mid = { .Kp=7,  .Ki=0.4, .Kd=0, .limit=10000 }; 
PID      Pitch_Speed_PID_Mid = { .Kp=1,  .Ki=0, .Kd=0, .limit=20000 };
PID_Smis Yaw_Place_PID_Mid 	 = { .Kp=5,  .Ki=0, .Kd=0, .limit=10000 };
PID      Yaw_Speed_PID_Mid 	 = { .Kp=1,  .Ki=0, .Kd=0, .limit=20000 };

/* 拨弹盘PID */
PID 	 Pin_Speed_Pid 		 = { .Kp=20, .Ki=0, .Kd=0, .limit=10000 };

/* 摩擦轮PID */
PID		 Rub_Left_Speed_PID  = {.Kp=7, .Ki=0, .Kd=0, .limit=10000 };
PID		 Rub_Right_Speed_PID = {.Kp=7, .Ki=0, .Kd=0, .limit=10000 };

/* 拨弹盘 */
int16_t Pin_Target     = -4000;        // 拨弹速度
int16_t Pin_Back_Speed = 5000;         // 退弹速度
uint8_t Stuck_time     = 0;  		   // 卡弹时间
uint8_t Pin_Back_Time  = 0;		 	   // 退弹时间
 
/* 遥控器开启检测 */
int Cnt = 0;  // 射击
int cnt = 0;  // 云台

/* 电机数据结构体 */
GM6020_TypeDef yaw_data,  pitch_data;
M2006_TypeDef  pin_data;
RM3508_TypeDef rub_left_data, rub_right_data;

/* 裁判系统结构体 */
RMQueue_Handle Referee_queue;

// 定义2个串口缓冲区当做DMA双缓冲区
uint8_t Usart3_Referee_buffer[2][REFEREE_BUFFER_LEN];
uint8_t IMU_flag    = 0;

/* 机构运行状态 */
eAimAction AimAction = AIM_STOP;
eDeviceState PC_State, IMU_State, Remote_State, Referee_State;
eShootAction ShootAction = SHOOT_STOP;

/* 摩擦轮关闭 */
void Shoot_Close()
{
	PID_Control(rub_left_data.Speed,  0,  &Rub_Left_Speed_PID);
	PID_Control(rub_right_data.Speed, 0, &Rub_Right_Speed_PID);
	
	limit(Rub_Left_Speed_PID.pid_out, RM3508_LIMIT, -RM3508_LIMIT);
	limit(Rub_Right_Speed_PID.pid_out, RM3508_LIMIT, -RM3508_LIMIT);
	
	can1_send_data[RUB_LEFT]  = (int16_t)Rub_Left_Speed_PID.pid_out;
	can1_send_data[RUB_RIGHT] = (int16_t)Rub_Right_Speed_PID.pid_out;
}

/* 拨弹盘关闭 */
void Pin_Close()
{
	PID_Control(pin_data.Speed,  0,  &Pin_Speed_Pid);
	limit(Pin_Speed_Pid.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can1_send_data[PIN] = (int16_t)Pin_Speed_Pid.pid_out;;	
}

/* 云台关闭 */
void Gimbal_Close()
{
	can2_send_data[YAW] = 0;
	can2_send_data[PITCH] = 0;				
	MotorSend(&hcan2, 0x2FF, can2_send_data);
}

/* 键鼠控制 */
void MouseKeyControlProcess(Mouse *mouse, Key_t key, Key_t Lastkey) 
{
	rx_ct_flag = 3;
	
	limit (mouse ->x,100,-100);
	limit (mouse ->y,100,-100);
	limit (mouse ->z,100,-100);	
}

/* 急停模式 */
void STOPControlProcess()
{
	rx_ct_flag = 2;
}

/* 斜坡函数 */
int16_t RAMP_int16(int16_t target, int16_t now, int16_t ramp)
{
    int16_t buffer = target - now;
    if (buffer > 0)
    {
        if (buffer > ramp)
            now += ramp;
        else
            now += buffer;
    }
    else
    {
        if (buffer < -ramp)
            now += -ramp;
        else
            now += buffer;
    }
    return now;
}


/* 虚拟串口PC通信接收回调函数 */
void VCOMM_CallBack(uint8_t fun_code, uint16_t id, uint8_t *data, uint8_t len)
{
    static int64_t time = 0;
    if(id == 0 && fun_code == 0 ){
        uint64_t StandardTimeStamp;
        memcpy(&StandardTimeStamp, data, sizeof(StandardTimeStamp));      // 时间戳同步
        Aim_Rx.TimeStamp_setoff = StandardTimeStamp - xTaskGetTickCount();
        Aim_Rx.Rx_flag            = 0;
    }
    
    if ( id == 0 && fun_code == 1 ){
        memcpy(&Aim_Rx_infopack, data, sizeof(Aim_Rx_info));        //自瞄数据
        Aim_Rx.Rx_flag            = 1;
        Aim_Tx.Time_Gap = xTaskGetTickCount() - time;
        time = xTaskGetTickCount();
    }
    
//    if (id == 1 && fun_code == 1 )
//        memcpy(&Radar_Chassis_Speed, data, sizeof(Radar_Chassis_Speed));    //雷达数据
    
      Feed_Dog(&pc_dog);
}

/* DMA回调函数 */
void HAL_UART_IdleCpltCallback(UART_HandleTypeDef *huart)
{
	/* 遥控器 */
	if(huart==(&huart3))
	{
		__HAL_DMA_DISABLE(&hdma_usart3_rx);
		HAL_UART_Receive_DMA(&huart3,(uint8_t*)remote_receive_data,18);
	}
	
	// /* 陀螺仪 */
	// if(huart==(&huart1))
	// {
	// 	__HAL_DMA_DISABLE(&hdma_usart1_rx);
	// 	HAL_UART_Receive_DMA(&huart1,(uint8_t*)IMU_Receive_Data,IMU_Usart2_Len);
	// }	
}

/* CAN回调函数 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if(hcan->Instance==CAN1)
	{
		uint16_t ID = CAN_Receive_DataFrame(&hcan1,can1_receive_data);
		switch(ID){
			case 0x201: // 拨弹盘， 2006, id:1
				M2006_Receive(&pin_data,can1_receive_data);
				break;
			case 0x202: // 左摩擦轮， 3508, id:2
				RM3508_Receive(&rub_left_data,can1_receive_data);
				break;	 
			case 0x203: // 右摩擦轮， 3508, id:3
				RM3508_Receive(&rub_right_data,can1_receive_data);
				break;

			default: break;		
		}
	}
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if(hcan->Instance==CAN2)
	{
		uint16_t ID = CAN_Receive_DataFrame(&hcan2,can2_receive_data);     
		switch(ID){
			case 0x209: // yaw轴，6020，id:5
				GM6020_Receive(&yaw_data,can2_receive_data);
			  break;
			case 0x20A: // pitch轴，6020,id:6
				GM6020_Receive(&pitch_data,can2_receive_data);
				break;			
			default: break;		
		}		
	}
}
