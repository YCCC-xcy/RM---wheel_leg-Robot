#include "communicate_task.h"
#include "bmi088_task.h"
#include "bsp_fdcan.h"
#include "dj_motor_ctrl.h"
#include "remote_control.h"
#include "gimbal_task.h"
#include "detect_task.h"
#include "user_lib.h"
#include "referee_data.h"
#include "crc.h"
#include "usbd_cdc_if.h"
#include "freertos.h"
#include "detect_task.h"
#include "gimbal_task.h"
extern int Init_flag;
static void Gimbal_data_transfer(void);
static void Vision_data_transfer(void);
static void Vision_data_receive(void);
mini_data_t auto_data;
key_buf_t key_buf;
extern bmi088_real_data_t bmi088_real_data;
extern fp32 INS_quat[4];
extern gimbal_move_t gimbal_move;
chassis_data_t chassis_data;
extern error_t error_list[ERROR_LIST_LENGHT + 1];


void communicate_task(void const * argument)
{
	 auto_data.auto_yaw_set = 0;
   auto_data.auto_pitch_set = 0;
   auto_data.auto_fireFlag = 0;
	 static uint32_t system_time;
	 system_time = xTaskGetTickCount();
	 detect_init(system_time);
	while(1)
	{
	 // 接收视觉（Vision）数据
     Vision_data_receive();
     // 将数据发送到视觉端
     Vision_data_transfer();
	   Gimbal_data_transfer();//双板通信
		 Remote_Message_Moniter(&remote_ctrl);
		 key_control();
		 recover_motor();
		 detect_task_(system_time);
		 osDelay(5);
	}
}
 

static void Vision_data_receive(void)
{
    static VisionToGimbal_t vision_receive_data;
    
    // 简单帧头判断
    if (myUsbRxData[0] == 'S' && myUsbRxData[1] == 'P')
    {
        // 校验 CRC16
        if (check_crc16(myUsbRxData, sizeof(VisionToGimbal_t)))
        {
            // CRC 校验成功，拷贝数据
            memcpy(&vision_receive_data, myUsbRxData, sizeof(VisionToGimbal_t));

            // 根据 mode 更新自动瞄准/开火参数
            switch (vision_receive_data.mode)
            {
                case 0: // 视觉模式：关闭控制与开火
                    auto_data.auto_yaw_set = 0;
                    auto_data.auto_pitch_set = 0;
                    auto_data.auto_fireFlag = 0;
                   auto_data.auto_yaw_vel = 0;
                   auto_data.auto_yaw_acc = 0;
                   auto_data.auto_pitch_vel = 0;
                   auto_data.auto_pitch_acc = 0;
                    break;
                
                case 1: // 仅位置控制，不开火
                    auto_data.auto_yaw_set = vision_receive_data.yaw;
                    auto_data.auto_pitch_set = vision_receive_data.pitch;
                    auto_data.auto_fireFlag = 0;
                auto_data.auto_yaw_vel  = vision_receive_data.yaw_vel;
                   auto_data.auto_yaw_acc  = vision_receive_data.yaw_acc;
                   auto_data.auto_pitch_vel = vision_receive_data.pitch_vel;
                   auto_data.auto_pitch_acc = vision_receive_data.pitch_acc;
                    break;

                case 2: // 控制并允许开火
                    auto_data.auto_yaw_set = vision_receive_data.yaw;
                    auto_data.auto_pitch_set = vision_receive_data.pitch;
                    auto_data.auto_fireFlag = 1;
                 auto_data.auto_yaw_vel  = vision_receive_data.yaw_vel;
                   auto_data.auto_yaw_acc  = vision_receive_data.yaw_acc;
                   auto_data.auto_pitch_vel = vision_receive_data.pitch_vel;
                   auto_data.auto_pitch_acc = vision_receive_data.pitch_acc;
                    break;
                
                default:
                    // 其它模式视为关闭自动控制
                    auto_data.auto_yaw_set = 0;
                    auto_data.auto_pitch_set = 0;
                    auto_data.auto_fireFlag = 0;
                auto_data.auto_yaw_vel = 0;
                   auto_data.auto_yaw_acc = 0;
                   auto_data.auto_pitch_vel = 0;
                   auto_data.auto_pitch_acc = 0;
                    break;
            }
        }
        
        // 清空 USB 接收缓冲，避免重复处理（建议使用环形缓冲优化）
        memset(myUsbRxData, 0, sizeof(VisionToGimbal_t));
    }
}
// 发送数据到视觉端
static void Vision_data_transfer(void)
{
    static GimbalToVision_t vision_data;
    static uint16_t bullet_count_serial = 0;
   
    extern fp32 INS_quat[4]; // INS_task.c 中提供的四元数

    vision_data.head[0] = 'S';
    vision_data.head[1] = 'P';
    vision_data.mode = 1; // 协议/模式号
    vision_data.bullet_speed = 24.1f;
    vision_data.bullet_count = bullet_count_serial++; // 弹计数自增
    const fp32 DEG2RAD = 0.017453292519943295f;
    
    // 使用 IMU 的角速度（单位 rad/s）
    vision_data.yaw_vel = bmi088_real_data.gyro[0];   // Yaw 角速度
    vision_data.pitch_vel = 0;//bmi088_real_data.gyro[2] // Pitch 角速度
    // 用矫正过后的角度计算四元数：确保输入为弧度（若为角度则先转换）
    
    const fp32 roll_deg  = bmi088_real_data.INS_angle[1];   // φ（可能为度或弧度）
    const fp32 pitch_deg = -bmi088_real_data.INS_angle[2];   // θ（可能为度或弧度）
    const fp32 yaw_deg   = bmi088_real_data.INS_angle[0];      // ψ（可能为度或弧度）

    // 按要求强制转换为弧度：若原值已为弧度，应删除乘以 DEG2RAD 的部分。
    const fp32 roll  = roll_deg * DEG2RAD;
    const fp32 pitch = pitch_deg * DEG2RAD;
    const fp32 yaw   = yaw_deg * DEG2RAD;

    const fp32 half_r = 0.5f * roll;
    const fp32 half_p = 0.5f * pitch;
    const fp32 half_y = 0.5f * yaw;

        const fp32 cr = cosf(half_r);
        const fp32 sr = sinf(half_r);
        const fp32 cp = cosf(half_p);
        const fp32 sp = sinf(half_p);
        const fp32 cy = cosf(half_y);
        const fp32 sy = sinf(half_y);

        // 四元数（w, x, y, z），ZYX（yaw-pitch-roll）组合
        vision_data.q[0] = cr * cp * cy + sr * sp * sy; // w
        vision_data.q[1] = sr * cp * cy - cr * sp * sy; // x
        vision_data.q[2] = cr * sp * cy + sr * cp * sy; // y
        vision_data.q[3] = cr * cp * sy - sr * sp * cy; // z
        
// 直接使用 INS_task 提供的角度（弧度）
    vision_data.yaw = yaw;
    vision_data.pitch = pitch;

        vision_data.omega[0] = bmi088_real_data.gyro[0]; // vx
        vision_data.omega[1] = bmi088_real_data.gyro[1]; // vy
        vision_data.omega[2] = bmi088_real_data.gyro[2]; // vz
        vision_data.alpha[0] = bmi088_real_data.accel[0]; // ax
        vision_data.alpha[1] = bmi088_real_data.accel[1]; // ay
        vision_data.alpha[2] = bmi088_real_data.accel[2]; // az
    
    

    // 计算 CRC16 并填充
    vision_data.crc16 = get_crc16((uint8_t*)&vision_data, sizeof(GimbalToVision_t) - sizeof(vision_data.crc16) );

    // 通过 USB VCP 发送给视觉端
    CDC_Transmit_HS((uint8_t*)&vision_data, sizeof(GimbalToVision_t));
    
}

static void Gimbal_data_transfer(void)
{
	uint8_t gimbal_mode;
	uint8_t buf[8];
	uint8_t vx_set;
	uint8_t vy_set;
	uint8_t key_err;
	uint8_t rc_err;	
  uint16_t rc_key_v;
	uint8_t rc_sl; 
	uint8_t rc_sr; 

	
	rc_err=gimbal_move.gimbal_rc->rc_lost;
	key_err = error_list[6].is_lost;
	
	if(gimbal_move.ControlMode ==Rc)
	rc_key_v =gimbal_move.gimbal_rc->key.v;			
	if(gimbal_move.ControlMode ==Key)
	rc_key_v = referee_mapping_data.new_remote_data_point->key;
	
	vx_set = (gimbal_move.gimbal_rc->rc.ch[CHASSIS_X_CHANNEL]+660)/20.0f;//(0-66)
	vy_set = (gimbal_move.gimbal_rc->rc.ch[CHASSIS_Y_CHANNEL]+660)/20.0f;//(0-66) 	
	rc_sl = gimbal_move.gimbal_rc->rc.s[RC_sl_channel];
	rc_sr = gimbal_move.gimbal_rc->rc.s[RC_sr_channel];
	
	gimbal_mode=gimbal_move.gimbal_mode;
	
	
	buf[0] = vx_set;
	buf[1] = vy_set;
	buf[2] = rc_err;
	buf[3] = rc_sl;
	buf[4] = gimbal_mode;
	buf[5] = key_err;
	memcpy(&buf[6],&rc_key_v,2);
	
	fdcanx_send_data(&hfdcan1,GIMBAL_ID,buf,8);
}

void get_chassis_data(chassis_data_t *chassis_data,uint8_t *buf)
{
	
	memcpy(&chassis_data->shoot_heat,&buf[0],2);
//	memcpy(&chassis_data->shoot_heat_limit,&buf[2],2);
	memcpy(&chassis_data->shooter_cooling_rate,&buf[4],2);
	chassis_data->vx_set 	= (buf[2]-33)*20;
	chassis_data->vy_set 	= (buf[3]-33)*20;
	chassis_data->rc_err 		= buf[6];
	chassis_data->rc_sr 		= buf[7];

}

int k_stade,k_last_stade;
uint8_t fire_mode = 0;
uint8_t relax_mode = 0;
void key_control(void)
{
  k_stade=referee_mapping_data.new_remote_data.key;

	if(k_stade==512&& k_last_stade==0)//f
	{
		fire_mode++;
		fire_mode%=2;
	}
	
	if(k_stade==32768&& k_last_stade==0)//b
	{
		relax_mode++;
		relax_mode%=2;
	}
	
	
 	k_last_stade=k_stade;

}

void recover_motor(void)
{
	  if(gimbal_move.ControlMode==Key)//key
	{
		if(referee_mapping_data.new_remote_data.key==32)//ctrl
		{
			 FDCAN1_CheckBusOff_AutoRecover();
			 dm_motor_clear_err(&hfdcan2, &motor[MotorPitch]);
			 osDelay(2);
			 dm_motor_enable(&hfdcan2, &motor[MotorPitch]);
			 osDelay(2);
			 MotorCtrlSend();
//			 gimbal_move.gimbal_mode=GIMBAL_ENCODER;
			 gimbal_move.gimbal_motor_angle_set[MotorYaw]=0;
		}
	}
}







