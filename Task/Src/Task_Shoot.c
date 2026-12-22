/*!
 * @file    Task_Shoot.h
 * @author  杨文岐  
 * @date    2024.3.19
 * @brief   射击任务
 */

#include "Task_Shoot.h"

/* 射击任务 */
void Task_Shoot(void *pvParameters)
{	
	static portTickType currentTime;
	for(;;)
	{       
		currentTime = xTaskGetTickCount();
		
		/* 遥控器模式 */
		if(RC_CtrlData.rc.s2 == 1)  Remote_Mode();

		/* 键鼠模式 */
		if(RC_CtrlData.rc.s2 == 3)   MouseKey_Mode();
		
		/* 急停模式 */
		if(RC_CtrlData.rc.s2 == 2)   Stop_Mode();

		
		MotorSend(&hcan1, 0x200, can1_send_data);
		
	    vTaskDelayUntil(&currentTime, 2);
	}
}

/* 遥控模式 */
static void Remote_Mode()
{
	/* 视觉不在线 */
	if(PC_State == Device_Offline) 
	{
		
			/* 摩擦轮关，拨弹盘关 */
			if(RC_CtrlData.rc.s1 == 2) // 下
			{
				Shoot_Close();
				Pin_Close(); 
			}
			
			/* 摩擦轮开，拨弹盘关 */
			if(RC_CtrlData.rc.s1 == 3) // 中
			{
				Shoot_Start();
				Pin_Close();
			}
			
			/* 摩擦轮开，拨弹盘开 */
			if(RC_CtrlData.rc.s1 == 1 && pin_back_flag ==0) // 上
			{
				Pin_Start();
				Shoot_Start();
				
				if(Motor_DetectStuck(&pin_data) == 1) // 堵转
				{
					pin_back_flag = 1;
				}
			}
			
			/* 退弹模式 */
			if(RC_CtrlData.rc.s1 == 1 && pin_back_flag ==1)
			{
				Pin_Back();    	 	 // 退弹
				Pin_Back_Time ++;    // 退弹时间积累
				
				if(Pin_Back_Time == 100)
				{
					pin_back_flag = 0;// 已退弹
					Pin_Back_Time = 0;
				}
			}

	}
	
	/* 视觉在线，陀螺仪在线 */
	if(PC_State == Device_Online && IMU_State == Device_Online)
	{
		 if(ABS (INS.ContinuousYaw - aim_yaw_target) <= Aim_Rx.Y_thre && ABS (INS.Pitch - aim_pitch_target)<= Aim_Rx.P_thre)
		 {
			
		 }
	}
}

/* 键鼠模式 */
static void MouseKey_Mode()
{
	/* 检测鼠标右键是否按下，用于开启摩擦轮 */
	if(RC_CtrlData.mouse.press_r ==1 && rub_wheel_flag ==0)
		mouse_flag = 1;      
	
	/* 右键已按下 */
	if(mouse_flag == 1)
	{
		Shoot_Start();       // 开启摩擦轮
		rub_wheel_flag = 1;  
	}
	
	/* 摩擦轮已开启 */
	if(rub_wheel_flag == 1)
	{
		/* 右键再次按下 */
		if(RC_CtrlData.mouse.press_r == 1)
		{
			Shoot_Close();   // 关闭摩擦轮
			rub_wheel_flag = 0;
			mouse_flag = 0;
		}
	}
	
	/* 摩擦轮开启状态下左键长按，开启拨弹盘 */
	if(rub_wheel_flag ==1 && pin_back_flag ==0)
	{
		if(RC_CtrlData.mouse.press_l == 1)
			Pin_Start(); 	// 开启拨弹盘

		if(pin_data.Speed < 1000)
			Stuck_time ++;    // 卡弹时间积累

		if(pin_data.Speed > 4000)
			Stuck_time = 0;

		if(Stuck_time == 200)
		{
			pin_back_flag = 1;// 退弹模式
			Stuck_time = 0;
		}
	}
	
	/* 退弹模式 */
	if(shoot_flag ==1 && pin_back_flag ==1)
	{
		Pin_Back();    	 	 // 退弹
		Pin_Back_Time ++;    // 退弹时间积累

		if(Pin_Back_Time == 100)	
		{
			pin_back_flag = 0;// 已退弹
			Pin_Back_Time = 0;
		}
	}
}

/* 急停模式 */
static void Stop_Mode()
{
	Shoot_Close();  	   // 关闭摩擦轮
	Pin_Close();    	   // 关闭拨弹盘
	Stuck_time = 0;		   // 卡弹时间清零	
}

/* 检查函数 */
static void Check()
{
	Cnt ++;
	if(Cnt >10)
	{
		Cnt = 0;
		
		if(shoot_flag == 2)
			shoot_check_flag = 1;
	}
}

/* 摩擦轮开启 */
static void Shoot_Start()
{
	PID_Control(rub_left_data.Speed,  rub_left_target,  &Rub_Left_Speed_PID);
	PID_Control(rub_right_data.Speed, rub_right_target, &Rub_Right_Speed_PID);
	
	limit(Rub_Left_Speed_PID.pid_out, RM3508_LIMIT, -RM3508_LIMIT);
	limit(Rub_Right_Speed_PID.pid_out, RM3508_LIMIT, -RM3508_LIMIT);
	
	can1_send_data[RUB_LEFT]  = (int16_t)Rub_Left_Speed_PID.pid_out;  
	can1_send_data[RUB_RIGHT] = (int16_t)Rub_Right_Speed_PID.pid_out;
}

/* 拨弹盘开启 */
static void Pin_Start()
{
	PID_Control(pin_data.Speed, Pin_Target, &Pin_Speed_Pid);
	limit(Pin_Speed_Pid.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can1_send_data[PIN] = (int16_t)Pin_Speed_Pid.pid_out;	
}

/* 退弹模式 */
static void Pin_Back() 
{
	PID_Control(pin_data.Speed, Pin_Back_Speed, &Pin_Speed_Pid);
	limit(Pin_Speed_Pid.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can1_send_data[PIN] = (int16_t)Pin_Speed_Pid.pid_out;	
//	MotorSend(&hcan1, 0x200, can1_send_data);	
}

