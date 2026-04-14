#include "shoot_task.h"
#include "gimbal_task.h"
#include "tim.h"
#include "math.h"
#include "vofa_task.h"
#include "dj_motor_ctrl.h"
#include "communicate_task.h"
#include "gimbal_behaviour.h"
#include "shoot_behaviour.h"
#include "referee_data.h"
#include "detect_task.h"
extern referee_mappingdata_t referee_mapping_data;//图传链路结构体
extern gimbal_move_t gimbal_move;
extern error_t error_list[ERROR_LIST_LENGHT + 1];
extern uint8_t relax_mode ;
//在当前比例下摩擦轮最大能到达转速29-->9300rpm
fp32 fric1=-6000,fric2=6000;//7000
fp32 trig_base_speed=10000.0f;
fp32 trig_back_speed=5000.0f;
fp32 angle_target;
uint8_t fire_flag = 1,last_fire_flag=0,fire_flag_c=1;
static void shoot_init(gimbal_move_t *shoot_init);
static void shoot_feedback_update(gimbal_move_t *feedback_update);
static void shoot_control_loop(gimbal_move_t *control_loop);
static void shoot_mode_set_rc(gimbal_move_t *rc_mode_set);
static void fric_motor_control(gimbal_move_t * control_loop);
static void trig_motor_control(gimbal_move_t * control_loop);
static fp32 trig_block_detect_Serial(gimbal_move_t * control_loop);//连发
void trig_block_detect_single(gimbal_move_t * control_loop,fp32 *angle_set);//单发
extern chassis_data_t chassis_data;

void shoot_control(void const * argument)
{
		vTaskDelay(SHOOT_TASK_INIT_TIME);

    shoot_init(&gimbal_move);

		while(1)
		{
		shoot_mode_set_rc(&gimbal_move);           //发射机构开关选择
		shoot_control_set(&gimbal_move);
			
		if(chassis_data.shooter_cooling_rate!=0)
		trig_heat_limit(&gimbal_move);
		
		fric_motor_control(&gimbal_move);					//摩擦轮控制量配置	
    trig_motor_control(&gimbal_move);			
		shoot_feedback_update(&gimbal_move);			//发射电机数据更新	 
		shoot_control_loop(&gimbal_move);					//摩擦轮和拨弹盘输出值计算
			
		if (chassis_data.rc_err==1&&error_list[6].is_lost==1)
		CAN_cmd_DJ(0, 0, 0);
    if (chassis_data.rc_err==0&&error_list[6].is_lost==0)
  	CAN_cmd_DJ(0, 0, 0);
		if (relax_mode==1)
		CAN_cmd_DJ(0, 0, 0);
		
	  CAN_cmd_DJ(gimbal_move.shoot_motor[Motor_trigger].give_current,gimbal_move.shoot_motor[Motor_friction_R].give_current,gimbal_move.shoot_motor[Motor_friction_L].give_current); 	
		
		osDelay(1);
	  }
}

//发射机构初始化
static void shoot_init(gimbal_move_t *shoot_move_init)
{
  if(shoot_move_init == NULL)
	{
		return;
	}
	uint8_t i=0;
		
	fp32 shoot_motor_speed_max[3]={16358,16358,16358};
	fp32 shoot_motor_speed_min[3]={-16358,-16358,-16358};

	shoot_moter_pid_all_Init();	
	
	//电机数据指针获取
	for(i=0;i<num_dji;i++)
	{
		shoot_move_init->shoot_speed_max[i] = shoot_motor_speed_max[i];
		shoot_move_init->shoot_speed_min[i] = shoot_motor_speed_min[i];
		shoot_move_init->shoot_motor[i].gimbal_motor_measure = get_motor_measure_point(i+1);
	}
	
	shoot_move_init->shoot_mode = FIRE_OFF;
	shoot_move_init->trig_mode = Cease_fire;
	shoot_move_init->fric_mode = STOP;
}




//发射机构数据更新
static void shoot_feedback_update(gimbal_move_t *shoot_move_feedback)
{
  if (shoot_move_feedback == NULL)
  {
        return;
  }
	uint8_t i=0;
  for(i=0;i<num_dji;i++)
	{
		//正转跳变
		if(shoot_move_feedback->motor_ecd_last[i]>5000&&shoot_move_feedback->shoot_motor[i].gimbal_motor_measure->ecd<=4000)
			 shoot_move_feedback->shoot_ecd_cnt[i]++;
		//反转跳变
		if(shoot_move_feedback->motor_ecd_last[i]<=4000&&shoot_move_feedback->shoot_motor[i].gimbal_motor_measure->ecd>5000)
			 shoot_move_feedback->shoot_ecd_cnt[i]--;
		   shoot_move_feedback->motor_ecd_last[i] =shoot_move_feedback->shoot_motor[i].gimbal_motor_measure->ecd;
		   shoot_move_feedback->shoot_angle_back[i]=(shoot_move_feedback->shoot_motor[i].gimbal_motor_measure->ecd*ECD_TO_ANGLE+shoot_move_feedback->shoot_ecd_cnt[0]*360.0f)*ANGLE_TO_2006;    
	}
	shoot_move_feedback->shoot_debug1.data1=shoot_move_feedback->shoot_motor[0].gimbal_motor_measure->speed_rpm;
	shoot_move_feedback->shoot_debug1.data2=shoot_move_feedback->shoot_motor[1].gimbal_motor_measure->speed_rpm;
	shoot_move_feedback->shoot_debug1.data3=shoot_move_feedback->shoot_motor[2].gimbal_motor_measure->speed_rpm;
}


//发射机构模式设置
void shoot_mode_set_rc(gimbal_move_t *rc_mode_set)
{
    if(rc_mode_set == NULL)
    {
        return;
    }
		
		if(rc_mode_set->ControlMode==Rc)
		{	
			if(chassis_data.rc_sr== 1||chassis_data.rc_sr== 3)//中,上 rc_mode_set->gimbal_rc->rc.s[0] == 3||rc_mode_set->gimbal_rc->rc.s[0] == 1//rc_mode_set->gimbal_rc->rc.s[0] == 1
			{
					rc_mode_set->shoot_mode=FIRE_ON;
			}
			else
			{
					rc_mode_set->shoot_mode=FIRE_OFF;
			} 
		}
		if(rc_mode_set->ControlMode==Key)
		{	
					if(fire_mode==1)//f开摩擦轮 
				{
						rc_mode_set->shoot_mode=FIRE_ON;
				}
				else
				{
					 rc_mode_set->shoot_mode=FIRE_OFF;
				}

		}
}


void shoot_control_set(gimbal_move_t *shoot_move_control)
{
	if(shoot_move_control == NULL)
	{
		return;
	}
	if(shoot_move_control->shoot_mode==FIRE_OFF)
	{
  CAN_cmd_DJ(0, 0, 0); 
	}
	shoot_motor_behaviour_set(shoot_move_control);
}

//发射机构控制
static void shoot_control_loop(gimbal_move_t *pid_loop)
{
    if (pid_loop == NULL)
    {
        return;
    }
    if(pid_loop->trig_mode == Serial_fire)//Serial_fire
	  {
    pid_loop->shoot_motor[Motor_trigger].give_current=PID_calc(&pid_loop->shoot_motor_pid[trig_speed_pid_1],pid_loop->shoot_motor[Motor_trigger].gimbal_motor_measure->speed_rpm,pid_loop->shoot_motor[0].speed_set);//PID计算
		}
		if(pid_loop->trig_mode == Single_fire)
	  {
		PID_calc(&pid_loop->shoot_motor_pid[trig_angle_pid],pid_loop->shoot_angle_back[Motor_trigger],angle_target);//设定角度 
		pid_loop->shoot_motor[Motor_trigger].give_current=PID_calc(&pid_loop->shoot_motor_pid[trig_speed_pid],pid_loop->shoot_motor[Motor_trigger].gimbal_motor_measure->speed_rpm,pid_loop->shoot_motor_pid[trig_angle_pid].out);//PID计算
	  }
	  pid_loop->shoot_motor[Motor_friction_R].give_current=PID_calc(&pid_loop->shoot_motor_pid[friction_R_speed_pid],pid_loop->shoot_motor[Motor_friction_R].gimbal_motor_measure->speed_rpm,pid_loop->shoot_motor[Motor_friction_R].speed_set);//PID计算
	
	  pid_loop->shoot_motor[Motor_friction_L].give_current=PID_calc(&pid_loop->shoot_motor_pid[friction_L_speed_pid],pid_loop->shoot_motor[Motor_friction_L].gimbal_motor_measure->speed_rpm,pid_loop->shoot_motor[Motor_friction_L].speed_set);//PID计算
	  if(pid_loop->trig_mode == Cease_fire)
	  {
		 pid_loop->shoot_motor[Motor_trigger].give_current=PID_calc(&pid_loop->shoot_motor_pid[trig_speed_pid_1],pid_loop->shoot_motor[Motor_trigger].gimbal_motor_measure->speed_rpm,0);;
		}
}



static void fric_motor_control(gimbal_move_t * control_loop)
{
	if (control_loop == NULL)
  {
      return;
  }

	if(control_loop->fric_mode == STOP)
	{
		control_loop->shoot_motor[Motor_friction_R].speed_set = 0;
		control_loop->shoot_motor[Motor_friction_L].speed_set = 0;

	}
	else if(control_loop->fric_mode == START)
	{
		control_loop->shoot_motor[Motor_friction_R].speed_set = fric1 ;
		control_loop->shoot_speed_set[Motor_friction_R]=fric1;
		control_loop->shoot_motor[Motor_friction_L].speed_set = fric2 ;
		control_loop->shoot_speed_set[Motor_friction_L]=fric2;

	}
}


static void trig_motor_control(gimbal_move_t * control_loop)
{	 

		/*不同发射模式下的目标值设定*/
		if(control_loop->trig_mode == Serial_fire)
		{
			control_loop->shoot_motor[0].speed_set = trig_block_detect_Serial(control_loop);//TRIG_BASE_SPEED;
			control_loop->shoot_speed_set[0]=trig_block_detect_Serial(control_loop);
		}
		else if(control_loop->trig_mode == Single_fire)
		{
//			if(fire_flag_c==0)
//      trig_block_detect_single(control_loop,&angle_target);//TRIG_BASE_SPEED;
//			if(fire_flag_c==1)
//			angle_target=control_loop->shoot_angle_back[0];
		}
	 else
	 {
		control_loop->shoot_motor[0].speed_set = 0;
	 }
	
}


//连发模式
static fp32 trig_block_detect_Serial(gimbal_move_t * control_loop)
{
	static fp32 trig_speed_set,temp_speed;
	static int16_t   NoMove_counter;
	static uint8_t   NoMove_flag;
	
	//拨弹盘转一圈拨出去8个
	//2006减速比为36:1
	//rpm/60/36 为拨弹盘一秒转的圈数
	//*8等于一秒发弹
	//开火

	if(control_loop->trig_mode == Serial_fire)
	{
		trig_speed_set = trig_base_speed;/*-- 30发每秒 --*/
		
		temp_speed = trig_speed_set;
		
		/*-- 收到开火标志位 --*/
		if(control_loop->shoot_mode ==FIRE_ON)
		{
			/*-- 正常转动 --*/
			if(control_loop->shoot_motor[0].gimbal_motor_measure->speed_rpm >15 && NoMove_flag ==0)
			{
				trig_speed_set = temp_speed;
				NoMove_counter =0;
			}
			
			/*-- 卡弹转动 --*/
			else if( control_loop->shoot_motor[0].gimbal_motor_measure->speed_rpm <= 15 && NoMove_flag ==0 )
			{
				trig_speed_set = temp_speed;						
				NoMove_counter ++;
				if( NoMove_counter >= 250 ) 
				{
					NoMove_flag = 1;
					NoMove_counter = 200;
				}	
			}
			/*-- 反向转动 --*/
			else if( NoMove_flag != 0)
			{
				trig_speed_set =-trig_back_speed;
				
				NoMove_counter--;
				
				if(NoMove_counter <= 0)
				{
				NoMove_flag = 0;
				NoMove_counter = 0;
				}
			}
		}
		
		/*-- 没有收到开火标志位 --*/
		else 
		{
				trig_speed_set = 0;
		}
	}
	else
		trig_speed_set = 0;
	return trig_speed_set;
}

//单发模式
void trig_block_detect_single(gimbal_move_t * control_loop,fp32 *angle_set)
{
	if(control_loop->shoot_mode ==FIRE_ON)
	{
		/*-- 收到开火标志位 --*/

					*angle_set = control_loop->shoot_angle_back[0] +0.8f;// 
					fire_flag = 0;
				
	}
	else if(control_loop->shoot_mode ==FIRE_OFF)
	{
			   fire_flag = 1;
	}
}



void shoot_moter_pid_all_Init(void)
{
	//TRIG_单发pid
	float TRIG_ANGLE[3] = {TRIG_ANGLE_PID_KP,TRIG_ANGLE_PID_KI,TRIG_ANGLE_PID_KD};
	float TRIG_SPEED[3] = {TRIG_SPEED_PID_KP,TRIG_SPEED_PID_KI,TRIG_SPEED_PID_KD};
	//TRIG_连发pid
  float TRIG_SPEED_Serial_fire[3] = {TRIG_SPEED_PID_KP_1,TRIG_SPEED_PID_KI_1,TRIG_SPEED_PID_KD_1};
	//FIRETION_R
	float FIRETION_R_SPEED[3] = {FIRETION_R_SPEED_PID_KP,FIRETION_R_SPEED_PID_KI,FIRETION_R_SPEED_PID_KD};
	//FIRETION_L
	float FIRETION_L_SPEED[3] = {FIRETION_L_SPEED_PID_KP,FIRETION_L_SPEED_PID_KI,FIRETION_L_SPEED_PID_KD};
	
	PID_init(&gimbal_move.shoot_motor_pid[trig_angle_pid],PID_POSITION,TRIG_ANGLE,TRIG_PID_ANGLE_MAX_OUT,TRIG_PID_ANGLE_MAX_IOUT);
	PID_init(&gimbal_move.shoot_motor_pid[trig_speed_pid],PID_POSITION,TRIG_SPEED,TRIG_PID_SPEED_MAX_OUT,TRIG_PID_SPEED_MAX_IOUT);

	PID_init(&gimbal_move.shoot_motor_pid[friction_R_speed_pid],PID_POSITION,FIRETION_R_SPEED,FIRETION_R_PID_SPEED_MAX_OUT,FIRETION_R_PID_SPEED_MAX_IOUT);

	PID_init(&gimbal_move.shoot_motor_pid[friction_L_speed_pid],PID_POSITION,FIRETION_L_SPEED,FIRETION_L_PID_SPEED_MAX_OUT,FIRETION_L_PID_SPEED_MAX_IOUT);
	
	PID_init(&gimbal_move.shoot_motor_pid[trig_speed_pid_1],PID_POSITION,TRIG_SPEED_Serial_fire,TRIG_PID_SPEED_MAX_OUT,TRIG_PID_SPEED_MAX_IOUT);
	
}



const DebugData* get_shoot_PID_Debug(void)
{
	return &gimbal_move.shoot_debug1;
}


uint16_t cnt;
uint16_t shoot_time;
void trig_heat_limit(gimbal_move_t * control_loop)
{
	shoot_time = (320 -chassis_data.shoot_heat -100)/(10.f/1000.f * 60 - (chassis_data.shooter_cooling_rate-5)/10.f/1000.f);
		
		if(gimbal_move.trig_mode==Serial_fire)
		{	
			cnt++;
		
			if(cnt >= (shoot_time-100))
			{
				gimbal_move.trig_mode=Cease_fire;
				cnt = 0;		
			}
		}
		else
		if(320 - chassis_data.shoot_heat <= 40)
		{
			 gimbal_move.trig_mode=Cease_fire;
			 cnt = 0;	
		}
}


