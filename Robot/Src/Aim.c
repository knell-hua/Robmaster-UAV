#include "Aim.h"
#include "string.h"
//#include "Data_Exchange.h"
//#include "IMU.h"
//#include "usb_task.h"
//#include "Gimbal.h"
/* 视觉 */
extern USBD_HandleTypeDef hUsbDeviceFS;
extern INS_t INS;
float DistanceHorizontal(Pose_t pose);
float Predicted_Gap = 0; 
struct Armor
{
    float x;
    float y;
    float z;
    double yaw;
} Armor;

aim_Data Aim_Data;
Aim_Rx_info Aim_Rx_infopack;
Aim_Rx_t Aim_Rx = { .Fixed_Center_time = 0, .Fixed_Armor_time = 100, .K = 0.01903f, .Rx_State = TIMESTAMP ,.K_thre = 2.0f/3.0f};
Aim_Tx_t Aim_Tx;
double ballisticSolver(float horizontal, float vertical, double bullet_speed, double k);
float Get_bullet_fly_time( float horizontal, float bullet_speed, float angle_pitch);
float Get_Pitch_Angle_Compensation(float horizontal, float vertical, float bullet_speed, float k);
/* 给视觉发送信息 */
void Send_to_Vision()
{
////    uint16_t debug = 0;
////    static uint8_t Count = 0, Count_Max = 8; //控制发送频率，根据IMU频率更改，给视觉发送的频率 = IMU频率(1k) / Count_Max
////    if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && Aim_Rx.Rx_State == TIMESTAMP)
////        VCOMM_Transmit(0, 10, (uint8_t *)"give_me_time", sizeof("give_me_time"));//Get Vision TimeStamp
////    if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && Aim_Rx.Rx_State == COLOUR && (Referee_data_Rx.robot_color == 1 || !Referee_data_Rx.robot_color))
////        VCOMM_Transmit(2, 10, &Referee_data_Rx.robot_color, sizeof(Referee_data_Rx.robot_color));//Send Color电控：红1蓝0 视觉（要打的）：红0蓝1
////    if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && ++Count == Count_Max && Aim_Rx.Rx_State != TIMESTAMP && Aim_Rx.Rx_State != COLOUR){
////        Aim_Tx.TimeStamp     = xTaskGetTickCount() +  Aim_Rx.TimeStamp_setoff;
//        Aim_Tx.Quaternions.w=  IMU.q[0];
//        Aim_Tx.Quaternions.x = IMU.q[1];
//        Aim_Tx.Quaternions.y = IMU.q[2];
//        Aim_Tx.Quaternions.z = IMU.q[3];
//        VCOMM_Transmit(1, 10, (uint8_t *)&Aim_Tx, sizeof(Aim_Tx));
////        Count = 0;
////    }
//	
//        VCOMM_Transmit(1, 10, (uint8_t *)&SendVision, sizeof(SendVision));
	
    static uint8_t Count = 0, Count_Max = 6; //控制发送频率，根据IMU频率更改，给视觉发送的频率 = IMU频率(1k) / Count_Max
    if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && Aim_Rx.Rx_flag == -1)
        VCOMM_Transmit(0, 1, (uint8_t *)"give_me_time", sizeof("give_me_time"));//Get Vision TimeStamp
    if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && ++Count == Count_Max && Aim_Rx.Rx_flag != -1){
        Aim_Tx.TimeStamp     = xTaskGetTickCount() +  Aim_Rx.TimeStamp_setoff;
        Aim_Tx.Quaternions.W = INS.q[0];
        Aim_Tx.Quaternions.X = INS.q[1];
        Aim_Tx.Quaternions.Y = INS.q[2];
        Aim_Tx.Quaternions.Z = INS.q[3];
        VCOMM_Transmit(1, 1, (uint8_t *)&Aim_Tx, sizeof(Aim_Tx));
        Count = 0;
    }	
	
}

void AimRef_Update(){
//	  if(Aim_Data.Flag == 1 && (ReceiveVisionData.data.x  != 0  || ReceiveVisionData.data.y != 0)){
//		 if(RecodeAIM == 0){
//     Aim_Data.Recode_Yaw    = Aim_Rx.Predicted_Center_Yaw;
//	   Aim_Data.Recode_Pitch  = Aim_Rx.Predicted_Center_Pitch;
//		 RecodeAIM ++;
//		 }  
//     Aim_Data.Ref_Yaw    = Aim_Rx.Predicted_Center_Yaw;
//	   Aim_Data.Ref_Pitch  = Aim_Rx.Predicted_Center_Pitch;
//		}
//		 else{
//     Aim_Data.Recode_Yaw    = 0.5 *(Aim_Rx.Predicted_Center_Yaw + Aim_Data.Recode_Yaw);
//	   Aim_Data.Recode_Pitch  = 0.5 *(Aim_Rx.Predicted_Center_Pitch + Aim_Data.Recode_Pitch);
//		 
//		 }

}
float offsat = 0,speed = 0;

/* 自瞄补偿 */
        float yaw ;
        float yaw_v;
        float r;
        float x_v;
        float y_v ;
        float z_v ;
        float r1;
        float r2;
        float dz;
        float temp_pitch;
        float armor_x,armor_y,armor_z;

void Aim_Offset(){
    /* 自瞄系统正在测试中 */
    static int16_t Shoot_time_Gap = 0, Shoot_time_cnt = 0;      //射击间隔(击打能量机关需要间隔且单发)
    static float Bullet_fly_time = 0 , Bullet_Speed = 0;//动态预测时间
    static float Tar_horizontal, Tar_vertical, Tar_angle_pitch;//弹道模型
    static float distance_min = 0;//获得最近装甲板
    static  uint8_t idx = 0;  //索引
    int use_1 = 1;
    float s_bias = 0 ;         //枪口前推的距离
    float z_bias = 0.20;         //yaw轴电机到枪口水平面的垂直距离

      /* 自瞄模式 */
    if (PC_State == Device_Online)
	{
//        Aim_Rx.Rx_State == UPDATING ? Predicted_Gap = 0 : Predicted_Gap ++;//量测更新,在视觉空窗期电控去预测
        //预测时间ms
        Aim_Rx.Predicted_Armor_time  =  (Aim_Rx.Fixed_Armor_time  + Aim_Rx_infopack.delay + Bullet_fly_time + Predicted_Gap) / 1000.0f ;
#if DEBUG_OFFSET
        Aim_Rx.Predicted_Center_time = 0;//预测时间ms
        Aim_Rx.Predicted_Armor_time  =  0 ;
#endif   
        /* Center_Pose更新(预测) */
        yaw = Aim_Rx_infopack.data.yaw;
        yaw_v = Aim_Rx_infopack.data.v_yaw;
        x_v = Aim_Rx_infopack.data.vx;
        y_v = Aim_Rx_infopack.data.vy;
        z_v = Aim_Rx_infopack.data.vz;
        Aim_Rx.Predicted_Center_Pose.x = Aim_Rx_infopack.data.x;
        Aim_Rx.Predicted_Center_Pose.y = Aim_Rx_infopack.data.y;
        Aim_Rx.Predicted_Center_Pose.z = Aim_Rx_infopack.data.z;
        r1 = Aim_Rx_infopack.data.r1;
        r2 = Aim_Rx_infopack.data.r2;
        dz = Aim_Rx_infopack.data.dz;

		st.k = Aim_Rx.K; 


        Aim_Rx.Predicted_Center_Pose.HorizontalDistance = DistanceHorizontal(Aim_Rx.Predicted_Center_Pose);
        Aim_Data.HorizontalDistance = DistanceHorizontal(Aim_Rx.Predicted_Center_Pose);
		Aim_Data.id = Aim_Rx_infopack.data.id;
        Tar_horizontal        = Aim_Rx.Predicted_Center_Pose.HorizontalDistance;
        Tar_vertical          = Aim_Rx.Predicted_Center_Pose.z;

//		Bullet_fly_time = Aim_Rx.Predicted_Center_Pose.HorizontalDistance/23.0 * 1000.0;
        Bullet_Speed = 23;
        Aim_Rx.PitchOffset    = Get_Pitch_Angle_Compensation(Tar_horizontal, Tar_vertical, Bullet_Speed, Aim_Rx.K);  //单方向空气阻力
        Tar_angle_pitch       = atan2(Tar_vertical,Tar_horizontal);
				
        Bullet_fly_time       = Get_bullet_fly_time(Tar_horizontal, Bullet_Speed, Tar_angle_pitch + Aim_Rx.PitchOffset);
//      Bullet_fly_time       = 0.1;
        Aim_Rx.Predicted_Center_time = (Aim_Rx.Fixed_Center_time + Aim_Rx_infopack.delay + Bullet_fly_time + Predicted_Gap + Shoot_time_Gap) / 1000.0f;

        Aim_Rx.Predicted_Center_Pose.x = Aim_Rx_infopack.data.x + Aim_Rx.Predicted_Center_time * x_v;
        Aim_Rx.Predicted_Center_Pose.y = Aim_Rx_infopack.data.y + Aim_Rx.Predicted_Center_time * y_v;
        Aim_Rx.Predicted_Center_Pose.z = Aim_Rx_infopack.data.z + Aim_Rx.Predicted_Center_time * z_v;
        Aim_Rx.Predicted_Center_Yaw = yaw + Aim_Rx.Predicted_Center_time * yaw_v * 2.0;
				
		 //前哨站
		if(Aim_Rx_infopack.data.armor_number == ARMOR_NUM_OUTPOST)
		{
			for (int i = 0; i<3; i++) 
			{
				float tmp_yaw = Aim_Rx.Predicted_Center_Yaw + i * 2.0 * PI/3.0;  // 2/3PI
				float r =  (r1 + r2)/2;   //理论上r1=r2 这里取个平均值
				Aim_Rx.Predicted_Armor_Pose[i].x = Aim_Rx.Predicted_Center_Pose.x - r*sin(tmp_yaw);
				Aim_Rx.Predicted_Armor_Pose[i].y = Aim_Rx.Predicted_Center_Pose.y + r*cos(tmp_yaw);
				Aim_Rx.Predicted_Armor_Pose[i].z = Aim_Rx.Predicted_Center_Pose.z;
				Aim_Rx.Predicted_Armor_Yaw[i] = tmp_yaw;
			}
			//TODO 选择最优装甲板 选板逻辑你们自己写，这个一般给英雄用

		}
		else
		{
			for (int i = 0; i<4; i++) 
			{
				float tmp_yaw = Aim_Rx.Predicted_Center_Yaw + i * PI/2.0;  // PI/2
				float r = use_1 ? r1 : r2;
				Aim_Rx.Predicted_Armor_Pose[i].x = Aim_Rx.Predicted_Center_Pose.x;
				Aim_Rx.Predicted_Armor_Pose[i].y = Aim_Rx.Predicted_Center_Pose.y;
				if(ABS(yaw_v) > 0.01)
				{
					Aim_Rx.Predicted_Armor_Pose[i].x = Aim_Rx.Predicted_Center_Pose.x - r*sin(tmp_yaw);
					Aim_Rx.Predicted_Armor_Pose[i].y = Aim_Rx.Predicted_Center_Pose.y + r*cos(tmp_yaw);		
				}
				Aim_Rx.Predicted_Armor_Pose[i].z = use_1 ? Aim_Rx.Predicted_Center_Pose.z : Aim_Rx.Predicted_Center_Pose.z + dz;
				Aim_Rx.Predicted_Armor_Yaw[i] = tmp_yaw;
				use_1 = !use_1;
			}
		//2种常见决策方案：
		//1.计算枪管到目标装甲板yaw最小的那个装甲板
		//2.计算距离最近的装甲板


	//计算枪管到目标装甲板yaw最小的那个装甲板
			float yaw_diff_min = fabsf(Aim_Data.Ref_Yaw - Aim_Rx.Predicted_Armor_Yaw[0]);
			for (int i = 1; i<4; i++) 
			{
				float temp_yaw_diff = fabsf(Aim_Data.Ref_Yaw - Aim_Rx.Predicted_Armor_Yaw[i]);
				if (temp_yaw_diff < yaw_diff_min)
				{
					yaw_diff_min = temp_yaw_diff;
					idx = i;
				}
			}
			armor_x = Aim_Rx.Predicted_Armor_Pose[idx].x /*+ x_v * Aim_Rx.Predicted_Armor_time*/;
			armor_y = Aim_Rx.Predicted_Armor_Pose[idx].y /*+ y_v * Aim_Rx.Predicted_Armor_time*/;
			armor_z = Aim_Rx.Predicted_Armor_Pose[idx].z /*+ z_v * Aim_Rx.Predicted_Armor_time*/;
			
			temp_pitch = pitchTrajectoryCompensation(sqrt(armor_x * armor_x + armor_y * armor_y) + s_bias,
				armor_z + z_bias, Bullet_Speed);
			if(temp_pitch)
			Aim_Data.Ref_Pitch = - (float)temp_pitch * 180 / PI ;
			if(armor_x || armor_y)
			Aim_Data.Ref_Yaw = (float)(atan2(armor_y, armor_x)) * 180 / PI + INS.r * 360.0f ;//弹道补偿

//        Aim_Rx.Predicted_Armor_Pose.x = Aim_Rx.Predicted_Center_Pose.x - sin(Aim_Rx.Predicted_Center_Yaw) * r1;
//        Aim_Rx.Predicted_Armor_Pose.y = Aim_Rx.Predicted_Center_Pose.y + cos(Aim_Rx.Predicted_Center_Yaw) * r1;
//        Aim_Rx.Predicted_Armor_Pose.z = Aim_Rx.Predicted_Center_Pose.z;




//        if(ABS(atan( Aim_Rx.Predicted_Center_Pose.x / Aim_Rx.Predicted_Center_Pose.y )) * 180 / Pi<89)
//        if(ABS(-(atan( Aim_Rx.Predicted_Center_Pose.z/Aim_Rx.Predicted_Center_Pose.HorizontalDistance) * 180 / Pi )) <45)
//        Aim_Rx.Predicted_Center_Pitch   = -(atan( Aim_Rx.Predicted_Center_Pose.z/Aim_Rx.Predicted_Center_Pose.HorizontalDistance) * 180 / Pi ) ; 
		}
	}else Predicted_Gap = 0;
}

float thersold = 2.0f;
void Aim_Shoot()
{
	// Aim_Data.AimShoot = AimStop;
	// static float Data,LastData;
	// Data = Aim_Rx.Predicted_Center_Yaw;
	// if(Data == LastData)Aim_Data.Flag = 0;
	
	// int tim = 0;
	// if(ReceiveVisionData.data.id == ARMOR_HERO)
	// 	thersold = atan2(AM12_ARMOR_X / 2.0f,Aim_Rx.Predicted_Center_Pose.HorizontalDistance) * 180 / Pi;
	// else 	
	// 	thersold = atan2(AM02_ARMOR_X / 2.0f,Aim_Rx.Predicted_Center_Pose.HorizontalDistance) * 180 / Pi;

	// if(GimbalCtrl == gAim )
	// {
	// 	 Aim_Data.AimShoot = AimReady;
	// 	 if(ABS(Aim_Data.Ref_Yaw - IMU.Angle_Yawcontinuous) <= thersold &&ReceiveVisionData.data.tracking)
	// 		  Aim_Data.AimShoot = AimFire;
	// }
	// LastData =Data;
}
///* 虚拟串口PC通信接收回调函数 */
//void VCOMM_CallBack(uint8_t fun_code, uint16_t id, uint8_t *data, uint8_t len)
//{
//    static int64_t time = 0;
//    if(id == 1 && fun_code == 0 ){
//        uint64_t StandardTimeStamp;
//        memcpy(&StandardTimeStamp, data, sizeof(StandardTimeStamp));      // 时间戳同步
//        Aim_Rx.TimeStamp_setoff = StandardTimeStamp - xTaskGetTickCount();
////        Aim_Rx.Rx_flag            = 0;
//    }
//    
//    if ( id == 1 && fun_code == 1 ){
//        memcpy(&Aim_Rx_infopack, data, sizeof(Aim_Rx_info));        //自瞄数据
////        Aim_Rx.Rx_flag            = 1;
//			  Aim_Data.Flag                    = 1;  
//			  Aim_Rx.Rx_State  = UPDATING;
//        Aim_Tx.Time_Gap = xTaskGetTickCount() - time;
//        time = xTaskGetTickCount();
//    }
//		else {
//		Aim_Data.Flag = 0;
//		}

//    
//    if (id == 2 && fun_code == 1 ){				//雷达数据

//		}
//      Feed_Dog(&PC_Dog);
//}


/* 获得子弹飞行时间 */
float Get_bullet_fly_time( float horizontal, float bullet_speed, float angle_pitch) {
    float t;
    t = (float)((exp(Aim_Rx.K * horizontal) - 1) / (Aim_Rx.K * bullet_speed * cosf(angle_pitch)));//水平方向求得飞行时间 t
    if(t < 0){
        //由于严重超出最大射程，计算过程中浮点数溢出，导致t变成负数
        //重置t，防止下次调用会出现nan
        t = 0;
        return 0;
    }
    return t;
}
/* 获取旋转后装甲板的坐标和yaw */
void Get_Rotated_Armor_Pose(float *x, float *y, float *yaw, int direction)
{
    float new_x, new_y;
    float new_yaw;

    if (direction == 1) { // 顺时针旋转90°
        new_x = *y;
        new_y = -*x;
        new_yaw = *yaw - PI / 2; // 顺时针旋转 90°
    } else if (direction == -1) { // 逆时针旋转90°
        new_x = -*y;
        new_y = *x;
        new_yaw = *yaw + PI / 2; // 逆时针旋转 90°
    } else {
        return; // 无效旋转方向
    }

    // 更新旋转后的坐标和yaw
    *x = new_x;
    *y = new_y;
    *yaw = new_yaw;
}

///* 获取旋转后的装甲板坐标和yaw */
//void getArmorRotation(float armor_x, float armor_y, float yaw, Armor *left_armor, Armor *right_armor)
//{
//    // 装甲板相对于目标中心的坐标变换, 计算左转90°和右转90°后的位置
//    // 逆时针旋转90° 获取左装甲板
//    Get_Rotated_Armor_Pose(&armor_x, &armor_y, &yaw, -1);
//    left_armor->x = armor_x;
//    left_armor->y = armor_y;
//    left_armor->yaw = yaw; // 获取旋转后的yaw

//    // 顺时针旋转90° 获取右装甲板
//    Get_Rotated_Armor_Pose(&armor_x, &armor_y, &yaw, 1);
//    right_armor->x = armor_x;
//    right_armor->y = armor_y;
//    right_armor->yaw = yaw; // 获取旋转后的yaw
//}
/* 坐标点到原点水平距离 */
float DistanceHorizontal(Pose_t pose){
    return sqrt(  pose.x * pose.x + pose.y * pose.y);
}

/* 坐标点到原点的距离 */
float DistanceToOrigin(Pose_t pose){
    return sqrt(  pose.x * pose.x + pose.y * pose.y + pose.z * pose.z);
}


/* 单方向空气阻力弹道模型 利用飞行速度求Pitch轴竖直高度 */
float monoAirResistance_Model(float horizontal, float bullet_speed, float angle_pitch, float k){
    float actual_vertical, t;
    
    t = Get_bullet_fly_time(horizontal, bullet_speed, angle_pitch);
    actual_vertical = bullet_speed * sin(angle_pitch) * t - GRAVITY * t * t / 2; //得出子弹会打到的竖直高度
//    actual_vertical = (1 / k) * log(k * bullet_speed * sin(angle_pitch) * t + 1) - (GRAVITY * t*t)/( ( 1/k ) * (2 * t * bullet_speed * sin(angle_pitch) + 2) ); // 弹丸上升阻力模型
    return actual_vertical;
}

/* 求得Pitch轴角度补偿(单方向空气阻力，适用于远距离，小角度) */
float Get_Pitch_Angle_Compensation(float horizontal, float vertical, float bullet_speed, float k) {
    float temp_vertical, actual_vertical, error_vertical;
    float pitch, pitch_new;
    
    pitch = atan(vertical/ horizontal);
    temp_vertical = vertical;
    //迭代重力法
    for (uint8_t i = 0; i < 20; i++){
        pitch_new = atan(temp_vertical/horizontal);
        actual_vertical = monoAirResistance_Model(horizontal, bullet_speed, pitch_new, k);
        error_vertical = 0.3f * (vertical - actual_vertical);
        temp_vertical = temp_vertical + error_vertical;
        if (fabsf(error_vertical) < 0.0001f)
            break;
    }
    return (pitch_new - pitch) * 180 / PI;
}

void Aim_SendDown(){
	//    if(PC_State == Device_Online)
	// 	 Gimbal_action.vision_status = vision_online;
	// 	 else Gimbal_action.vision_status = vision_offline;
}