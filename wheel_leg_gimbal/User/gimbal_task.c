#include "gimbal_task.h"
#include "freertos.h"
#include "cmsis_os.h"
#include "Remote_Control.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "pid.h"
#include "gimbal_behaviour.h"
#include "detect_task.h"
#include "user_lib.h"
#include "vofa_task.h"
#include "referee_data.h"
#include "bmi088_task.h"
#include "bsp_uart.h"
#include "communicate_task.h"
#include "referee_data.h"
#include "stm32h7xx_hal.h"
extern referee_mappingdata_t referee_mapping_data;//图传链路结构体
gimbal_move_t gimbal_move;
uint8_t flag;
extern mini_data_t auto_data;
extern error_t error_list[ERROR_LIST_LENGHT + 1];
extern bmi088_real_data_t bmi088_real_data;
static void gimbal_init(gimbal_move_t *gimbal_move_init);
static void gimbal_data_feedback(gimbal_move_t *gimbal_move_feedback);
static void gimbal_control_set(gimbal_move_t *gimbal_move_control);
static void gimbal_control_pid_loop(gimbal_move_t *pid_loop);
static void gimbal_mode_set_rc(gimbal_move_t *rc_mode_set);
static void gimbal_mode_change_control_transit(gimbal_move_t *gimbal_mode_change);
uint8_t Init_flag=0;
extern chassis_data_t chassis_data;
extern uint8_t relax_mode ;
uint16_t offset_ecd=5751;

// 外部调用的 FDCAN 句柄，确保你的工程里有定义 hfdcan1
extern FDCAN_HandleTypeDef hfdcan1;

// ====================== 【配置选项：你只改这里】 ======================
#define FDCAN_BUS_OFF_RECOVER_MODE    1    // 1=直接重启FDCAN1  2=FDCAN降速模式
#define CONTINUOUS_CHECK_COUNT        50   // 连续检测50次0x07触发
// =====================================================================

// 连续计数变量
static uint32_t fdcan_bus_off_cont_count = 0;

/**
  * @brief  连续50次检测到FDCAN1 LEC=0x07后自动执行恢复逻辑
  */
void FDCAN1_CheckBusOff_AutoRecover(void)
{
    // ✅ 关键修正：从 PSR 寄存器读取 LEC（[2:0] 位）
    uint32_t lec = FDCAN1->PSR & 0x07;  

    if(lec == 0x07)  // 0x07 对应 Bus Off 错误
    {
        fdcan_bus_off_cont_count++;

        // 连续达到设定次数 → 触发恢复
        if(fdcan_bus_off_cont_count >= CONTINUOUS_CHECK_COUNT)
        {
            // 重置计数
            fdcan_bus_off_cont_count = 0;

            // ====================== 模式1：直接重启 FDCAN1 ======================
            #if (FDCAN_BUS_OFF_RECOVER_MODE == 1)
            HAL_FDCAN_Stop(&hfdcan1);
            HAL_Delay(100);  // 建议≥100ms，满足CAN规范
            HAL_FDCAN_Start(&hfdcan1);
            FDCAN1->ECR = 0x00;  // 清空错误计数
            #endif

            // ====================== 模式2：FDCAN 降速通信 ======================
            #if (FDCAN_BUS_OFF_RECOVER_MODE == 2)
            HAL_FDCAN_Stop(&hfdcan1);
            HAL_Delay(100);

            // 示例降速配置（根据你的实际时钟修改）
            hfdcan1.Init.NominalPrescaler = 48;
            hfdcan1.Init.NominalSyncJumpWidth = 1;
            hfdcan1.Init.NominalTimeSeg1 = 13;
            hfdcan1.Init.NominalTimeSeg2 = 2;

            if(HAL_FDCAN_Init(&hfdcan1) == HAL_OK)
            {
                HAL_FDCAN_Start(&hfdcan1);
                FDCAN1->ECR = 0x00;
            }
            #endif
        }
    }
    else
    {
        // 非 Bus Off 错误 → 清零连续计数
        fdcan_bus_off_cont_count = 0;
    }
}
void gimbal_control(void const * argument)
{	
	gimbal_init(&gimbal_move);
	while(1)
	{	
	FDCAN1_CheckBusOff_AutoRecover();
	gimbal_mode_set_rc(&gimbal_move);
	gimbal_mode_change_control_transit(&gimbal_move);
	gimbal_control_set(&gimbal_move);
	gimbal_data_feedback(&gimbal_move);
	gimbal_control_pid_loop(&gimbal_move);	
  //遥控器掉线
  if (chassis_data.rc_err==1&&error_list[6].is_lost==1)
  {
		gimbal_move.gimbal_motor_pitch->ctrl.tor_set=0;
		gimbal_move.gimbal_motor_yaw.give_current=0;
  }
	if (chassis_data.rc_err==0&&error_list[6].is_lost==0)
  {
		gimbal_move.gimbal_motor_pitch->ctrl.tor_set=0;
		gimbal_move.gimbal_motor_yaw.give_current=0;
  }
	if (relax_mode==1)
  {
		gimbal_move.gimbal_motor_pitch->ctrl.tor_set=0;
		gimbal_move.gimbal_motor_yaw.give_current=0;
  }
		MotorCtrlSend();
	  CAN_cmd_YAW(gimbal_move.gimbal_motor_yaw.give_current);
		osDelay(1);
	}
}

void gimbal_init(gimbal_move_t *gimbal_move_init)
{
	if(gimbal_move_init == NULL)
	{
		return;
	}
	uint8_t i;
	fp32 gimbal_motor_angle_max[2]={1000,0.45};
	fp32 gimbal_motor_angle_min[2]={-1000,-0.45};
	fp32 gimbal_motor_angle_auto_max[2]={1000,18.0};
	fp32 gimbal_motor_angle_auto_min[2]={-1000,-20.0};
	gimbal_move_init->gimbal_rc = get_remote_control_point();																	
	gimbal_move_init->gimbal_mode = GIMBAL_IMU;//GIMBAL_IMU
	gimbal_move_init->gimbal_mode_last = GIMBAL_IMU;//GIMBAL_IMU		
	gimbal_move_init->ControlMode=Rc;																	
	gimbal_moter_pid_all_Init();	
	
	for(i=0;i<2;i++)
	{
	//限幅
	gimbal_move_init->gimbal_angle_max[i] = gimbal_motor_angle_max[i];
	gimbal_move_init->gimbal_angle_min[i] = gimbal_motor_angle_min[i];
	gimbal_move_init->gimbal_angle_auto_max[i] = gimbal_motor_angle_auto_max[i];
	gimbal_move_init->gimbal_angle_auto_min[i] = gimbal_motor_angle_auto_min[i];			
	}
	gimbal_move_init->gimbal_motor_yaw.gimbal_motor_measure = get_motor_measure_point(MotorYaw);
	gimbal_move_init->gimbal_motor_pitch=motor_address_get(MotorPitch);
	bsp_can_init();
	dm_motor_init();
	osDelay(25000);
	MotorEnableSend();
	osDelay(1000);
	MotorCtrlSend();
	osDelay(1000);
	gimbal_move_init->gimbal_motor_angle_back[0]=motor_ecd_to_angle_change(gimbal_move_init->gimbal_motor_yaw.gimbal_motor_measure->ecd,offset_ecd);
	gimbal_move_init->gimbal_motor_angle_back[1]=gimbal_move_init->gimbal_motor_pitch->para.pos;
	if(gimbal_move_init->gimbal_mode == GIMBAL_ENCODER)
	{
	gimbal_move_init->gimbal_motor_angle_set[0]=gimbal_move_init->gimbal_motor_angle_back[0];
	gimbal_move_init->gimbal_motor_angle_set[1]=gimbal_move_init->gimbal_motor_angle_back[1];
	}
	if(gimbal_move_init->gimbal_mode == GIMBAL_IMU)
	{
	gimbal_move_init->gimbal_motor_angle_set[0]=bmi088_real_data.INS_angle[0];
	gimbal_move_init->gimbal_motor_angle_set[1]=bmi088_real_data.INS_angle[2];
	}
	Init_flag=1;
}

void gimbal_data_feedback(gimbal_move_t *gimbal_move_feedback)
{
	if(gimbal_move_feedback == NULL)
	{
		return;
	}
	gimbal_move_feedback->gimbal_motor_angle_back[0] = motor_ecd_to_angle_change(gimbal_move_feedback->gimbal_motor_yaw.gimbal_motor_measure->ecd,offset_ecd);

	gimbal_move_feedback->gimbal_motor_angle_back[1] = gimbal_move_feedback->gimbal_motor_pitch->para.pos;
}

void gimbal_mode_set_rc(gimbal_move_t *rc_mode_set)
{
    if(rc_mode_set == NULL)
    {
        return;
    }
		if(chassis_data.rc_err==1&&error_list[6].is_lost==0)
    {
			  rc_mode_set->ControlMode=Key;
    }
		if(chassis_data.rc_err==0&&error_list[6].is_lost==1)
		{
			 rc_mode_set->ControlMode=Rc;
		}
		
		
    if(rc_mode_set->ControlMode==Rc)
		{			
				if(chassis_data.rc_sr == 2)//下 
				{
						rc_mode_set->gimbal_mode=GIMBAL_IMU;
				}
//					if(rc_mode_set->gimbal_rc->rc.s[1] == 3)//中
//				{
//						rc_mode_set->gimbal_mode=GIMBAL_IMU;
//				}
				if(chassis_data.rc_sr == 1||chassis_data.rc_sr == 3)//上
				{
						rc_mode_set->gimbal_mode=GIMBAL_AUTO;
				} 
				else
				{
					   rc_mode_set->gimbal_mode=GIMBAL_IMU;
				}
	  }
		if(rc_mode_set->ControlMode==Key)
		{			
				if(referee_mapping_data.new_remote_data.mouse_right==1)//鼠标右键
				{
						rc_mode_set->gimbal_mode=GIMBAL_AUTO;
				}
				if(referee_mapping_data.new_remote_data.key==32)
       {	
				 rc_mode_set->gimbal_mode=GIMBAL_ENCODER;//其余情况下为陀螺仪控制
			 }	
       if(referee_mapping_data.new_remote_data.key!=32&&referee_mapping_data.new_remote_data.mouse_right!=1)
         rc_mode_set->gimbal_mode=GIMBAL_IMU;//其余情况下为陀螺仪控制				 
	  }
}


void gimbal_control_set(gimbal_move_t *gimbal_move_control)
{
	if(gimbal_move_control == NULL)
	{
		return;
	}
	if(gimbal_move_control->gimbal_mode==GIMBAL_RELAX)
	{
	gimbal_move.gimbal_motor_pitch->ctrl.tor_set=0;
	}
  gimbal_behaviour_control_set(&gimbal_move_control->gimbal_mode,&gimbal_move_control->gimbal_mode_last,gimbal_move_control);
}

void gimbal_control_pid_loop(gimbal_move_t *pid_loop)
{
	if(pid_loop == NULL)
	{
		return;
	}
  if(pid_loop->gimbal_mode==GIMBAL_ENCODER)
	{	
	/****************yaw***********/
	//6020
	PID_calc(&pid_loop->gimbal_encoder_pid[yaw_angle_encoder_pid],motor_ecd_to_angle_change(pid_loop->gimbal_motor_yaw.gimbal_motor_measure->ecd,offset_ecd),pid_loop->gimbal_motor_angle_set[MotorYaw]);//设定角度 
	pid_loop->gimbal_motor_yaw.give_current=PID_calc(&pid_loop->gimbal_encoder_pid[yaw_speed_encoder_pid],pid_loop->gimbal_motor_yaw.gimbal_motor_measure->speed_rpm,pid_loop->gimbal_encoder_pid[yaw_angle_encoder_pid].out);//PID计算
 /***************pitch***********/
	//4310
  PID_calc(&pid_loop->gimbal_encoder_pid[pitch_angle_encoder_pid],pid_loop->gimbal_motor_pitch->para.pos,pid_loop->gimbal_motor_angle_set[MotorPitch]);//设定角度 
	pid_loop->gimbal_motor_pitch->ctrl.tor_set=PID_calc(&pid_loop->gimbal_encoder_pid[pitch_speed_encoder_pid],pid_loop->gimbal_motor_pitch->para.vel,pid_loop->gimbal_encoder_pid[pitch_angle_encoder_pid].out);//PID计算
	}
	if(pid_loop->gimbal_mode==GIMBAL_IMU)
	{	
	/****************yaw***********/
	//6020
	PID_calc(&pid_loop->gimbal_imu_pid[yaw_angle_imu_pid],bmi088_real_data.INS_angle[0],pid_loop->gimbal_motor_angle_set[MotorYaw]);//设定角度
	pid_loop->gimbal_motor_yaw.give_current=-PID_calc(&pid_loop->gimbal_imu_pid[yaw_speed_imu_pid],bmi088_real_data.gyro[2],pid_loop->gimbal_imu_pid[yaw_angle_imu_pid].out);//PID计算
 /****************pitch***********/
	//4310
  PID_calc(&pid_loop->gimbal_imu_pid[pitch_angle_imu_pid],bmi088_real_data.INS_angle[2],pid_loop->gimbal_motor_angle_set[MotorPitch]);//设定角度 
	PID_calc(&pid_loop->gimbal_imu_pid[pitch_speed_imu_pid],pid_loop->gimbal_motor_pitch->para.vel,pid_loop->gimbal_imu_pid[pitch_angle_imu_pid].out);//PID计算
		
	if(pid_loop->gimbal_imu_pid[pitch_speed_imu_pid].out>0)
	pid_loop->gimbal_motor_pitch->ctrl.tor_set=-(pid_loop->gimbal_imu_pid[pitch_speed_imu_pid].out);
	if(pid_loop->gimbal_imu_pid[pitch_speed_imu_pid].out<0)
	pid_loop->gimbal_motor_pitch->ctrl.tor_set=-(pid_loop->gimbal_imu_pid[pitch_speed_imu_pid].out+0.5);
	}
	if(pid_loop->gimbal_mode==GIMBAL_AUTO)
	{	
	/****************yaw***********/
	//6020
	PID_calc(&pid_loop->gimbal_auto_pid[yaw_angle_auto_pid],bmi088_real_data.INS_angle[0],pid_loop->gimbal_motor_angle_set[MotorYaw]);//设定角度
	pid_loop->gimbal_motor_yaw.give_current=-PID_calc(&pid_loop->gimbal_auto_pid[yaw_speed_auto_pid],bmi088_real_data.gyro[2],pid_loop->gimbal_auto_pid[yaw_angle_auto_pid].out);//PID计算
 /****************pitch***********/
	//4310
  PID_calc(&pid_loop->gimbal_auto_pid[pitch_angle_auto_pid],bmi088_real_data.INS_angle[2],pid_loop->gimbal_motor_angle_set[MotorPitch]);//设定角度 
	PID_calc(&pid_loop->gimbal_auto_pid[pitch_speed_auto_pid],pid_loop->gimbal_motor_pitch->para.vel,pid_loop->gimbal_auto_pid[pitch_angle_auto_pid].out);//PID计算
//		if(fabs(pid_loop->gimbal_auto_pid[pitch_angle_auto_pid].set-pid_loop->gimbal_auto_pid[pitch_angle_auto_pid].fdb)<1)
//		{
			if(pid_loop->gimbal_auto_pid[pitch_speed_auto_pid].out>0)
			pid_loop->gimbal_motor_pitch->ctrl.tor_set=-(pid_loop->gimbal_auto_pid[pitch_speed_auto_pid].out);
			if(pid_loop->gimbal_auto_pid[pitch_speed_auto_pid].out<0)
			pid_loop->gimbal_motor_pitch->ctrl.tor_set=-(pid_loop->gimbal_auto_pid[pitch_speed_auto_pid].out+1.0);//0.9
//		}
//		else{
//		pid_loop->gimbal_motor_pitch->ctrl.tor_set=-(pid_loop->gimbal_auto_pid[pitch_speed_auto_pid].out);
//		}
  }
}


void gimbal_moter_pid_all_Init(void)
{
	float YAW_ANGLE_ENCODER[3] = {YAW_ANGLE_ENCODER_PID_KP,YAW_ANGLE_ENCODER_PID_KI,YAW_ANGLE_ENCODER_PID_KD};
	float YAW_SPEED_ENCODER[3] = {YAW_SPEED_ENCODER_PID_KP,YAW_SPEED_ENCODER_PID_KI,YAW_SPEED_ENCODER_PID_KD};
	float PITCH_ANGLE_ENCODER[3] = {PITCH_ANGLE_ENCODER_PID_KP,PITCH_ANGLE_ENCODER_PID_KI,PITCH_ANGLE_ENCODER_PID_KD};
	float PITCH_SPEED_ENCODER[3] = {PITCH_SPEED_ENCODER_PID_KP,PITCH_SPEED_ENCODER_PID_KI,PITCH_SPEED_ENCODER_PID_KD};
	
	float YAW_ANGLE_IMU[3] = {YAW_ANGLE_IMU_PID_KP,YAW_ANGLE_IMU_PID_KI,YAW_ANGLE_IMU_PID_KD};
	float YAW_SPEED_IMU[3] = {YAW_SPEED_IMU_PID_KP,YAW_SPEED_IMU_PID_KI,YAW_SPEED_IMU_PID_KD};
	float PITCH_ANGLE_IMU[3] = {PITCH_ANGLE_IMU_PID_KP,PITCH_ANGLE_IMU_PID_KI,PITCH_ANGLE_IMU_PID_KD};
	float PITCH_SPEED_IMU[3] = {PITCH_SPEED_IMU_PID_KP,PITCH_SPEED_IMU_PID_KI,PITCH_SPEED_IMU_PID_KD};

	float YAW_ANGLE_AUTO[3]={YAW_ANGLE_AUTO_PID_KP,YAW_ANGLE_AUTO_PID_KI,YAW_ANGLE_AUTO_PID_KD};
	float YAW_SPEED_AUTO[3]={YAW_SPEED_AUTO_PID_KP,YAW_SPEED_AUTO_PID_KI,YAW_SPEED_AUTO_PID_KD};
	float PITCH_ANGLE_AUTO[3]={PITCH_ANGLE_AUTO_PID_KP,PITCH_ANGLE_AUTO_PID_KI,PITCH_ANGLE_AUTO_PID_KD};
	float PITCH_SPEED_AUTO[3]={PITCH_SPEED_AUTO_PID_KP,PITCH_SPEED_AUTO_PID_KI,PITCH_SPEED_AUTO_PID_KD};
	
	
	PID_init(&gimbal_move.gimbal_encoder_pid[yaw_angle_encoder_pid],PID_POSITION,YAW_ANGLE_ENCODER,YAW_PID_ANGLE_ENCODER_MAX_OUT,YAW_PID_ANGLE_ENCODER_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_encoder_pid[yaw_speed_encoder_pid],PID_POSITION,YAW_SPEED_ENCODER,YAW_PID_SPEED_ENCODER_MAX_OUT,YAW_PID_SPEED_ENCODER_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_encoder_pid[pitch_angle_encoder_pid],PID_POSITION,PITCH_ANGLE_ENCODER,PITCH_PID_ANGLE_ENCODER_MAX_OUT,PITCH_PID_ANGLE_ENCODER_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_encoder_pid[pitch_speed_encoder_pid],PID_POSITION,PITCH_SPEED_ENCODER,PITCH_PID_SPEED_ENCODER_MAX_OUT,PITCH_PID_SPEED_ENCODER_MAX_IOUT);

	PID_init(&gimbal_move.gimbal_imu_pid[yaw_angle_imu_pid],PID_POSITION,YAW_ANGLE_IMU,YAW_PID_ANGLE_IMU_MAX_OUT,YAW_PID_ANGLE_IMU_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_imu_pid[yaw_speed_imu_pid],PID_POSITION,YAW_SPEED_IMU,YAW_PID_SPEED_IMU_MAX_OUT,YAW_PID_SPEED_IMU_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_imu_pid[pitch_angle_imu_pid],PID_POSITION,PITCH_ANGLE_IMU,PITCH_PID_ANGLE_IMU_MAX_OUT,PITCH_PID_ANGLE_IMU_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_imu_pid[pitch_speed_imu_pid],PID_POSITION,PITCH_SPEED_IMU,PITCH_PID_SPEED_IMU_MAX_OUT,PITCH_PID_SPEED_IMU_MAX_IOUT);
	
	PID_init(&gimbal_move.gimbal_auto_pid[0],PID_POSITION,YAW_ANGLE_AUTO,YAW_PID_ANGLE_AUTO_MAX_OUT,YAW_PID_ANGLE_AUTO_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_auto_pid[1],PID_POSITION,YAW_SPEED_AUTO,YAW_PID_SPEED_AUTO_MAX_OUT,YAW_PID_SPEED_AUTO_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_auto_pid[2],PID_POSITION,PITCH_ANGLE_AUTO,PITCH_PID_ANGLE_AUTO_MAX_OUT,PITCH_PID_ANGLE_AUTO_MAX_IOUT);
	PID_init(&gimbal_move.gimbal_auto_pid[3],PID_POSITION,PITCH_SPEED_AUTO,PITCH_PID_SPEED_AUTO_MAX_OUT,PITCH_PID_SPEED_AUTO_MAX_IOUT);
	
}

static void gimbal_mode_change_control_transit(gimbal_move_t *gimbal_mode_change)
{
    if (gimbal_mode_change == NULL)
    {
        return;
    }	

		 if (gimbal_mode_change->gimbal_mode_last != GIMBAL_ENCODER && gimbal_mode_change->gimbal_mode == GIMBAL_ENCODER)
    {
        gimbal_mode_change->gimbal_motor_angle_set[0] = gimbal_mode_change->gimbal_motor_angle_back[0];
			  gimbal_mode_change->gimbal_motor_angle_set[1] = gimbal_mode_change->gimbal_motor_angle_back[1];
    }
		 if (gimbal_mode_change->gimbal_mode_last != GIMBAL_IMU && gimbal_mode_change->gimbal_mode == GIMBAL_IMU)
    {
        gimbal_mode_change->gimbal_motor_angle_set[0] = bmi088_real_data.INS_angle[0];
			  gimbal_mode_change->gimbal_motor_angle_set[1] = bmi088_real_data.INS_angle[2];
    }
		 if (gimbal_mode_change->gimbal_mode_last != GIMBAL_IMU && gimbal_mode_change->gimbal_mode == GIMBAL_IMU)
    {
        gimbal_mode_change->gimbal_motor_angle_set[0] = bmi088_real_data.INS_angle[0];
			  gimbal_mode_change->gimbal_motor_angle_set[1] = bmi088_real_data.INS_angle[2];
    }
		if (gimbal_mode_change->gimbal_mode_last != GIMBAL_RELAX && gimbal_mode_change->gimbal_mode == GIMBAL_RELAX)
    {
				gimbal_move.gimbal_motor_pitch->ctrl.tor_set=0;
    }
		gimbal_mode_change->gimbal_mode_last = gimbal_mode_change->gimbal_mode;
}


//死区限制
#define rc_deadline_limit(input, output, dealine)        \
	{                                                    \
		if ((input) > (dealine) || (input) < -(dealine))e \
		{                                                \
			(output) = (input);                          \
		}                                                \
		else                                             \
		{                                                \
			(output) = 0;                                \
		}                                                \
	}

fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
       
    int32_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > 4096)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if (relative_ecd < -4096)
    {
        relative_ecd += ECD_RANGE;
    }
   
    return relative_ecd * MOTOR_ECD_TO_RAD;
}


uint8_t flag;
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(hfdcan);
  static uint8_t first_time_flag = 0;
  if(first_time_flag != 0) {
     flag=1;
  }
  first_time_flag++;
}
