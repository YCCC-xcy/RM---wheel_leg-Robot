#include "communicate_task.h"
#include "remote_control.h"
#include "fdcan.h"
#include "user_lib.h"
#include "chassis_task.h"
#include "motor_task.h"
#include "referee_data.h"
#include "ui_task.h"
#include "dj_motor.h"
extern Referee_System_t  Referee_System;
gimbal_data_t gimbal_data;
extern LegAllDate_t Leg_data;
static void chassis_data_transfer(void);
static void dispose_gimbal_mode(gimbal_data_t *gimbal_data);
static void SuperPower_Control(void);

void communicate_task(void const * argument)
{
	osDelay(5000);
	ui_init();
	while(1)
	{
		key_control();
		chassis_data_transfer();
		SuperPower_Control();
	  Remote_Message_Moniter(&remote_ctrl);
//		ui_init_step_task();
//    // 正常运行时的 UI 更新
//    if (ui_inited)
//    ui_task();
		
		if(gimbal_data.key_err==0&&Leg_data.Leg_RC->rc_lost==1)
		ControlMode=1;
		if(gimbal_data.key_err==1&&Leg_data.Leg_RC->rc_lost==0)
		ControlMode=0;	
		
		if(gimbal_data.rc_data.rc_key_v==32768)//b
		{
			 chassis_mode = 0;	
		}
		
		osDelay(3);
	}
}



void get_gimbal_data(gimbal_data_t *gimbal_data,uint8_t *buf)
{
	gimbal_data->rc_data.vx_set 	= (buf[0]-33)*20;
	gimbal_data->rc_data.vy_set 	= (buf[1]-33)*20;
	gimbal_data->key_err		      = buf[5];
	gimbal_data->rc_err 					= buf[2];
	gimbal_data->rc_data.rc_sl 		= buf[3];
	gimbal_data->gimbal_mode      = buf[4];
	gimbal_data->rc_data.rc_key_v_last = gimbal_data->rc_data.rc_key_v;
	memcpy(&gimbal_data->rc_data.rc_key_v,&buf[6],2);
}



static void chassis_data_transfer(void)
{
	uint8_t vx_set;
	uint8_t vy_set;
	uint8_t rc_err;	
	uint8_t ch4;
	uint8_t rc_sl; 
	uint8_t rc_sr; 
	
	uint8_t buf[8];
	uint16_t shoot_heat;
	uint16_t shoot_heat_limit;
	uint16_t shooter_cooling_rate;

	shoot_heat=Referee_System.ext_power_heat_data.shooter_17mm_1_barrel_heat;
	shoot_heat_limit=Referee_System.ext_robot_status.shooter_cooling_limit;
	shooter_cooling_rate=Referee_System.ext_robot_status.shooter_cooling_rate;
	
	ch4    = (Leg_data.Leg_RC->rc.ch[4]+660)/20.0f;
	vx_set = (Leg_data.Leg_RC->rc.ch[0]+660)/20.0f;//(0-66)
	vy_set = (Leg_data.Leg_RC->rc.ch[1]+660)/20.0f;//(0-66) 	
	rc_sr = Leg_data.Leg_RC->rc.s[0];
	rc_err= Leg_data.Leg_RC->rc_lost;
	
	memcpy(&buf[0],&shoot_heat,2);
	memcpy(&buf[4],&shooter_cooling_rate,2);
	buf[2] = vx_set;
	buf[3] = vy_set;
	buf[4] = ch4;
	buf[6] = rc_err;
	buf[7] = rc_sr;
	
	fdcanx_send_data(&hfdcan2,0x213,buf,8);
}


const gimbal_data_t * get_gimbal_data_point(void)
{
	return &gimbal_data;
}


const rc_data_t * get_gimbal_rc_data_point(void)
{
	return &gimbal_data.rc_data;
}


int k_stade,k_last_stade;
uint8_t leg_mode = 0;
uint8_t wheel_mode = 0;
uint8_t chassis_mode = 0;
uint8_t fire_mode = 0;
void key_control(void)
{
  k_stade=gimbal_data.rc_data.rc_key_v;

	if(k_stade==2048&& k_last_stade==0)//z
	{
		leg_mode++;
		leg_mode%=2;
	}
	
	if(k_stade==4096&& k_last_stade==0)//x
	{
		wheel_mode++;
		wheel_mode%=2;
	}
	
	if(k_stade==16&& k_last_stade==0)//shift
	{
		chassis_mode++;
		chassis_mode%=2;
	}
	
	if(k_stade==512&& k_last_stade==0)//f
	{
		fire_mode++;
		fire_mode%=2;
	}
	
	
	
	
	
	
 	k_last_stade=k_stade;

}

static void SuperPower_Control(void)
{
	
	CAN_cmd_SuperPower(	Referee_System.ext_robot_status.chassis_power_limit);
	
}