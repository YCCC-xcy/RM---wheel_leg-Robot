#include "ui_task.h"
#include "ui.h"
#include "chassis_task.h"
#include "communicate_task.h"
#include "referee_data.h"
#include "motor_task.h"
#include "referee.h"
extern uint8_t fire_mode ;
extern uint8_t chassis_mode;
extern Referee_System_t  Referee_System;
extern uint8_t ControlMode;
void FricMode_Update(void);
//static void EnemyColor_Update(void);
//static void CapBuffer_Update(void);
////static void TrigMode_Update(void);
//static void ChassisStatus_Update(void);
static void ControlMode_Update(void);

void ui_init(void);


void zero_to_one_loop(int16_t *angle)
{
  *angle =(*angle > 360) ? *angle - 360 : *angle;
	*angle =(*angle < 0) ? *angle + 360 : *angle ;
}

uint8_t i=0;
void ui_task(void)
{
		FricMode_Update();
//		EnemyColor_Update();
//		CapBuffer_Update();
//		ChassisStatus_Update();
////		TrigMode_Update();
		ControlMode_Update();
//		if(gimbal_data.rc_data.rc_key_v & KEY_PRESSED_OFFSET_B)
//			ui_init();
		osDelay(50);
}




void FricMode_Update(void)
{
	static uint8_t mode,last_mode,state,last_state,mode1,last_mode1;
	last_mode = mode;
	last_state = state;
	last_mode1 = mode1;
	if(fire_mode==1 && Referee_System.ext_robot_status.power_management_shooter_output == 1)
	{
		ui_default_Shoot_FricStatusR->rx = 300;
		ui_default_Shoot_FricStatusR->ry = 300;
																			
		ui_default_Shoot_FricStatusL->rx = 300;
		ui_default_Shoot_FricStatusL->ry = 300;

		mode = 0;
	}
	else if(fire_mode==0||Referee_System.ext_robot_status.power_management_shooter_output == 0 )
	{
		ui_default_Shoot_FricStatusR->rx = 0;
		ui_default_Shoot_FricStatusR->ry = 0;
		
		ui_default_Shoot_FricStatusL->rx = 0;
		ui_default_Shoot_FricStatusL->ry = 0;
		mode = 1;
	}
		
	if(gimbal_data.gimbal_mode==3)
	{
		mode1 = 0;
		ui_default_Shoot_FricStatusR->color = 0;
		ui_default_Shoot_FricStatusL->color = 0;
	}
	else
	{
		mode1 = 1;
		ui_default_Shoot_FricStatusR->color = 8;
		ui_default_Shoot_FricStatusL->color = 8;
	}
	if(chassis_mode==1)
	{
		ui_default_Shoot_TrigStatusL->color = 2;
		ui_default_Shoot_TrigStatusR->color = 2;
		state = 0;
	}
	else
	{
		ui_default_Shoot_TrigStatusL->color = 7;
		ui_default_Shoot_TrigStatusR->color = 7;
		state = 1;
	}
	
	if((mode != last_mode) || (state != last_state) || (mode1 != last_mode1))
	_ui_update_default_Shoot_0();
		
}

//static void EnemyColor_Update(void)
//{
//	if(gimbal_data.EnemyColor == BLUE)
//	{
//		ui_default_AIMBOT_EnemyColor->color = 6;
//	}
//	else
//	{
//		ui_default_AIMBOT_EnemyColor->color = 5;
//	}
//	
//	ui_default_AIMBOT_EnemyColor->end_y = ui_default_AIMBOT_EnemyColor->start_y + FricSpeed*5.0f;
//		_ui_update_default_AIMBOT_0();
//}

//static void CapBuffer_Update(void)
//{
//	if(SuperPowerState == OPEN)
//	{	
//		ui_default_CAP_Buffer->color = 1;
//	}
//	else
//	{
//		ui_default_CAP_Buffer->color = 8;
//	}
//	ui_default_CAP_Buffer->end_x = ((SuperPower_data.voltage-4.5f)/10.7f)*712 + ui_default_CAP_Buffer->start_x;
//	_ui_update_default_CAP_0();
//}


//extern fp32 yaw_diff;
//static void ChassisStatus_Update(void)
//{
//	static int16_t start_angle;
//	static int16_t end_angle;
//	
//	start_angle = (int16_t)(330 - yaw_diff);
//	zero_to_one_loop(&start_angle);
//	ui_default_ChassisStatus_Rotate->start_angle = start_angle;

//	end_angle = (int16_t)(30 - yaw_diff);
//	zero_to_one_loop(&end_angle);
//	ui_default_ChassisStatus_Rotate ->end_angle =end_angle;

//	if(chassis_move.chassis_mode == CHASSIS_VECTOR_FLY)
//	{
//		ui_default_ChassisStatus_ChassisRound->color = 5;
//		ui_default_ChassisStatus_ChassisRound->width = 15;
//	}
//	else
//	{
//		ui_default_ChassisStatus_ChassisRound->color = 7;
//		ui_default_ChassisStatus_ChassisRound->width = 3;
//	}

//	_ui_update_default_ChassisStatus_0();
//}

static void ControlMode_Update(void)
{
	static uint8_t state,last_state;
	last_state = state;
	
	if(ControlMode == 0)
	{
		ui_default_Control_ControlMode->width = 100;
		state = 1;
	}
	else if(gimbal_data.ControlMode == 1)
	{
		state = 0;
		ui_default_Control_ControlMode->width = 0;
	}
	
	if(state != last_state)
	_ui_update_default_Control_0();
}

// 全局变量：记录 UI 初始化步骤
uint8_t ui_init_step = 0;
uint8_t ui_inited = 0;

void ui_init_step_task(void)
{
    if (ui_inited) return; // 初始化完成后不再执行

    switch(ui_init_step)
    {
			  case 0:
            ui_draw_init();   // <-- 必须第一个发这个！
            ui_init_step = 1;
            break;
        case 1:
            _ui_init_default_CAP_0();
            ui_init_step = 2;
            break;
        case 2:
            _ui_init_default_AIMBOT_0();
            ui_init_step = 3;
            break;
        case 3:
            _ui_init_default_ChassisStatus_0();
            ui_init_step = 4;
            break;
        case 4:
            _ui_init_default_Shoot_0();
            ui_init_step = 5;
            break;
        case 5:
            _ui_init_default_Control_0();
            ui_inited = 1; // 标记初始化完成
            break;
        default:
            break;
    }
}
	
// UI 图号初始化（裁判系统 0x0301 指令）
void ui_draw_init(void)
{
    // 图号绑定指令 0x0301
    uint8_t buf[12] = {0};
    
    // 数据帧头
    buf[0] = 0xA5;
    buf[1] = 0x03; // 数据长度
    buf[2] = 0x01;
    buf[3] = 0x01; // 帧序列号
    buf[4] = 0x00; // 操作：添加图元
    buf[5] = 0x00;
    buf[6] = 0x00;
    
    // 图号：1~10
    buf[7] = 0x01;
    buf[8] = 0x02;
    buf[9] = 0x03;
    buf[10] = 0x04;
    buf[11] = 0x05;
    
    // 发送给裁判系统
    Referee_DMA_TX(buf, 12);
}	


void ui_init(void)
{
	ui_self_id =0x67; //Referee_System.ext_robot_status.robot_id;
//	ui_init_default_Mode();

}