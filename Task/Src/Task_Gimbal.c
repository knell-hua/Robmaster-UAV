/*!
 * @file    Task_Gimbal.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   云台控制任务
 */

#include "Task_Gimbal.h"
#include "ins_task.h"

uint16_t yaw_cnt = 0;
uint8_t imu_flag = 0, imu_flag2 = 0, yaw_mid_flag = 0;

/* 云台任务 */
void Task_Gimbal(void *pvParameters)
{
	static portTickType currentTime;
	for(;;)
	{
		currentTime = xTaskGetTickCount();

		/* 云台归中 */
		if(gimbal_mid_flag == 0)
			Gimbal_Init();

		/* 控制云台 */
		if(gimbal_mid_flag == 1)
		{
			/* 遥控器模式 */
			if(RC_CtrlData.rc.s2 == 1) Remote_Mode();
			
			/* 键鼠模式 */
			if(RC_CtrlData.rc.s2 == 3) MouseKey_Mode();
			
			/* 急停模式 */
			if(RC_CtrlData.rc.s2 == 2) Stop_Mode();
				
			/* 发送数据 */
			MotorSend(&hcan2, 0x2FF, can2_send_data);
		}
	    vTaskDelayUntil(&currentTime, 2);
	}
}



/* 遥控模式 */
static void Remote_Mode()
{
	/* 陀螺仪在线 */
	if(IMU_State == Device_Online)
	{
		imu_yaw_target   -= (RC_CtrlData.rc.ch0 - 1024) * 0.0007;
		imu_pitch_target += (RC_CtrlData.rc.ch1 - 1024) * 0.0006;
		Gimbal_Move();
	}
	
	/* 陀螺仪不在线 */
	if(IMU_State == Device_Offline)
	{
		remote_yaw_target   += (RC_CtrlData.rc.ch0 - 1024) * 0.01;
		remote_pitch_target -= (RC_CtrlData.rc.ch1 - 1024) * 0.01;
		Gimbal_Move();
	}
}

/* 键鼠模式 */
static void MouseKey_Mode()
{
	Gimbal_Close();
}

/* 急停模式 */
static void Stop_Mode()
{
	Gimbal_Close();
}	


/* 云台初始归中函数 */
static void Gimbal_Init()
{
	cnt++;
	
	if(cnt >0 && cnt <1000)
	{
		/* yaw轴 */
		expect_yawinit = QuickCentering(yaw_data.MchanicalAngle, Yaw_Mid);
		expect_yawinit = RAMP_int16(expect_yawinit, yaw_data.MchanicalAngle, ramp_yaw);			   // 斜坡归中	
		PID_Control_Smis(yaw_data.MchanicalAngle, expect_yawinit, &Yaw_Place_PID_Mid, yaw_data.Speed);
		PID_Control		(yaw_data.Speed, Yaw_Place_PID_Mid.pid_out, &Yaw_Speed_PID_Mid);
		limit(Yaw_Speed_PID_Mid.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
		
		
		/* pitch轴 */
		expect_pitchinit = QuickCentering(pitch_data.MchanicalAngle, Pitch_Mid);
		expect_pitchinit = RAMP_int16(expect_pitchinit, pitch_data.MchanicalAngle, ramp_pitch);   // 斜坡归中	
		PID_Control_Smis(pitch_data.MchanicalAngle, expect_pitchinit, &Pitch_Place_PID_Mid, pitch_data.Speed);
		PID_Control		(pitch_data.Speed, Pitch_Place_PID_Mid.pid_out, &Pitch_Speed_PID_Mid);
		limit(Pitch_Speed_PID_Mid.pid_out, GM6020_LIMIT, -GM6020_LIMIT);

			
		/* 发送数据 */
		can2_send_data[YAW]   = (int16_t)Yaw_Speed_PID_Mid.pid_out;
		can2_send_data[PITCH] = (int16_t)Pitch_Speed_PID_Mid.pid_out;
		MotorSend(&hcan2, 0x2FF, can2_send_data);
	   
	   if(cnt >= 900)
		{
			/* 记录数据 */
			imu_yaw_init   		= INS.YawTotalAngle;	 // 陀螺仪模式  
			imu_pitch_init 		= INS.Pitch;
			imu_yaw_target   	= INS.YawTotalAngle;
			imu_pitch_target 	= INS.Pitch;
			remote_yaw_target   = yaw_data.Angle;	 // 机械模式
			remote_pitch_target = pitch_data.Angle;
			remote_yaw_init     = yaw_data.Angle;
			remote_pitch_init   = pitch_data.Angle;		
			gimbal_mid_flag 	= 1;
			cnt 				= 0;
		}
	}
}

/* 云台运动函数 */
static void Gimbal_Move()
{
	/* 陀螺仪在线 */
	if(IMU_State == Device_Online)
	{
		limit(imu_yaw_target,   imu_yaw_init + 90,   imu_yaw_init - 170);    // 限位
		limit(imu_pitch_target, imu_pitch_init + 28, imu_pitch_init);  // 限位
		
		/* yaw轴 */
	//	imu_yaw_target = RAMP_int16(imu_yaw_target, INS.Yaw, ramp_yaw_imu);	// 斜坡
		PID_Control_Smis(INS.YawTotalAngle, imu_yaw_target, &IMU_Yaw_Place_PID, INS.Gyro[Z_]);
		PID_Control		(INS.Gyro[Z_], IMU_Yaw_Place_PID.pid_out, &IMU_Yaw_Speed_PID);
		limit(IMU_Yaw_Speed_PID.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
		can2_send_data[YAW] = (int16_t)IMU_Yaw_Speed_PID.pid_out;

		/* pitch轴 */
		pitch.ffout = FeedForward_Cal(&pitch.AngelFF, imu_pitch_target); // 鍓嶉 
		PID_Control_Smis(INS.Pitch, imu_pitch_target, &IMU_Pitch_Place_PID, INS.Gyro[Y_]);
		PID_Control     (INS.Gyro[Y_], IMU_Pitch_Place_PID.pid_out, &IMU_Pitch_Speed_PID);
		limit(IMU_Pitch_Speed_PID.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
		can2_send_data[PITCH] = (int16_t)(IMU_Pitch_Speed_PID.pid_out + pitch.ffout);
	}
	
	/* 陀螺仪不在线 */
	if(IMU_State == Device_Offline)
	{
		limit(remote_yaw_target, remote_yaw_init + 3868, remote_yaw_init - 2048); // 限位	
		limit(remote_pitch_target, remote_pitch_init, remote_pitch_init - 435); // 限位	
		
		/* yaw轴 */
		remote_yaw_target = RAMP_int16(remote_yaw_target, yaw_data.Angle, ramp_yaw_imu);	// 斜坡
		PID_Control_Smis(yaw_data.Angle, remote_yaw_target, &Yaw_Place_PID, yaw_data.Speed);
		PID_Control		(yaw_data.Speed, Yaw_Place_PID.pid_out, &Yaw_Speed_PID);
		limit(Yaw_Speed_PID.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
		can2_send_data[YAW] = (int16_t)Yaw_Speed_PID.pid_out;
		
		/* pitch轴 */
		PID_Control_Smis(pitch_data.Angle, remote_pitch_target, &Pitch_Place_PID, pitch_data.Speed);
		PID_Control		(pitch_data.Speed, Pitch_Place_PID.pid_out, &Pitch_Speed_PID);
		limit(Pitch_Speed_PID.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
		can2_send_data[PITCH] = (int16_t)Pitch_Speed_PID.pid_out;
	}
}

