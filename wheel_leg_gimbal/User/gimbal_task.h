#ifndef GIMBAL_H
#define GIMBAL_H
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "dj_motor_ctrl.h"
#include "remote_control.h"
#include "struct_typedef.h"
#include "pid.h"
#include "vofa_task.h"
#include "user_lib.h"
#include "referee_data.h"


//摇杆死区
#define GIMBAL_RC_DEADLINE 30
//遥控器转化电机位置系数
#define RC_POS_SET_4310 0.000008
#define RC_POS_SET_6020 0.00036//0.00036
#define IMU_POS_SET_4310 0.00018
#define IMU_POS_SET_6020 0.00016//24
#define KEY_POS_SET_4310 0.00075
#define KEY_POS_SET_6020 0.00085
//2006系数(1/36/60*360°/40*30)30(2006):40
#define RPM_TO_ANGLE_2006 0.125f
//3508ecd->角度360/8192
#define ECD_TO_ANGLE 0.0439453125f
//3508总角度换算系数1/19/30*28
#define ANGLE_TO_3508 0.049122807018f
#define ANGLE_TO_2006 0.00018518518519
//RPM->角速度(1/60*360°/19)
#define RPM_TO_VEL_BACK_3508 3.1578947368f
#define ECD_RANGE 8191
//电机编码值转化成角度值
#define MOTOR_ECD_TO_RAD 0.0439506775729459 //360/8191  // 0.000766990394f 2*pi/8192     
typedef enum
{
	GIMBAL_RELAX = 0,
	GIMBAL_ENCODER,
	GIMBAL_IMU,
	GIMBAL_AUTO
}gimbal_mode_e;

typedef enum
{
	FIRE_OFF = 0,
	FIRE_ON
}shoot_mode_e;

typedef enum
{
	Single_fire=0,//单发
	Serial_fire,//连发
	Cease_fire,//停发
}trig_mode_e;

typedef enum
{
	STOP  = 0,
	START = 1,
}fric_mode_e;


typedef struct
{
  const motor_measure_t *gimbal_motor_measure;
  fp32 accel;
  fp32 speed;
  fp32 speed_set;
  int16_t give_current;
  int16_t last_give_current;
}dji_motor_t;


typedef enum
{
	yaw_angle_encoder_pid=0,
	yaw_speed_encoder_pid,
	pitch_angle_encoder_pid,
	pitch_speed_encoder_pid,
}gimbal_encoder_pid;

typedef enum
{
	yaw_angle_imu_pid=0,
	yaw_speed_imu_pid,
	pitch_angle_imu_pid,
	pitch_speed_imu_pid,
}gimbal_imu_pid;

typedef enum
{
	yaw_angle_auto_pid=0,
	yaw_speed_auto_pid,
	pitch_angle_auto_pid,
	pitch_speed_auto_pid,
}gimbal_auto_pid;


typedef enum
{	
	trig_angle_pid,
	trig_speed_pid,
	friction_R_speed_pid,
	friction_L_speed_pid,
  trig_speed_pid_1
}shoot_pid;

typedef enum
{
	Motor_trigger=0,
	Motor_friction_R,
	Motor_friction_L,
  num_dji
} shoot_motor;


typedef enum 
{       
   Rc,
   Key,
	 ImageTransfer
}ControlMode_e;

typedef struct
{
	//遥控器
	const Remote_Info_Typedef *gimbal_rc;
	//云台电机参数(0：yaw 1：pitch)
	motor_t *gimbal_motor_pitch;	
	dji_motor_t gimbal_motor_yaw;
	//云台电机PID(0:yaw_angle 1:yaw_speed 2:pitch_angle 3:pitch_speed)
	pid_type_def gimbal_encoder_pid[4];
	pid_type_def gimbal_imu_pid[4];
  //自瞄PID(0:yaw_angle 1:yaw_speed 2:pitch_angle 3:pitch_speed)
  pid_type_def gimbal_auto_pid[4];	
	//云台模式
	gimbal_mode_e gimbal_mode;
	//云台上次模式
	gimbal_mode_e gimbal_mode_last;
	//摩擦轮模式
	fric_mode_e fric_mode;
	//摩擦轮上次模式
	fric_mode_e fric_mode_last;
	//拨弹盘模式
	trig_mode_e trig_mode;
	//拨弹盘上次模式
	trig_mode_e trig_mode_last;
	//发射模式
	shoot_mode_e shoot_mode;
	//发射上次模式
	shoot_mode_e shoot_mode_last;
	//云台速度设置值
	fp32 gimbal_motor_speed_set[2];
	//云台速度返回值
	fp32 gimbal_motor_speed_back[2];
	//云台角度设置值
	fp32 gimbal_motor_angle_set[2];
	//云台角度返回值
	fp32 gimbal_motor_angle_back[2];
	//云台角度最值
	fp32 gimbal_angle_max[2];
	fp32 gimbal_angle_min[2];
	fp32 gimbal_angle_auto_max[2];
	fp32 gimbal_angle_auto_min[2];
  //发射电机参数
	dji_motor_t shoot_motor[3];	
	pid_type_def shoot_motor_pid[5];
	//发射速度返回值
	fp32 shoot_speed_back[3];
	//发射速度设置值
	fp32 shoot_speed_set[3];
  //发射角度返回值
	fp32 shoot_angle_back[3];
	//发射角度设置值
	fp32 shoot_angle_set[3];
	//发射角度最值
	fp32 shoot_speed_max[3];
	fp32 shoot_speed_min[3];	
	//发射电机编码器
	fp32 motor_ecd_last[3];
	fp32 shoot_ecd_cnt[3];
	

	//总控制模式		
	uint8_t ControlMode;
	//测试数据
	DebugData shoot_debug1;
	
}gimbal_move_t;


extern gimbal_move_t gimbal_move;
void gimbal_moter_pid_all_Init(void);
fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
float limit_angle(float angle,float limit_max,float limit_min);
void FDCAN1_CheckBusOff_AutoRecover(void);
#endif
