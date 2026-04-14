#ifndef __ARM_BEHAVIOUR_H
#define __ARM_BEHAVIOUR_H

#include "gimbal_task.h"

//编码器控制
/****************YAW********angle*************/
#define YAW_ANGLE_ENCODER_PID_KP                     15.0f
#define YAW_ANGLE_ENCODER_PID_KI                     0.00f
#define YAW_ANGLE_ENCODER_PID_KD                     50.1f
#define YAW_PID_ANGLE_ENCODER_MAX_OUT                200.0f 
#define YAW_PID_ANGLE_ENCODER_MAX_IOUT               0.0f 
/****************YAW********speed*************/
#define YAW_SPEED_ENCODER_PID_KP                     400.0f
#define YAW_SPEED_ENCODER_PID_KI                     0.00f
#define YAW_SPEED_ENCODER_PID_KD                     1.00f
#define YAW_PID_SPEED_ENCODER_MAX_OUT                25000.0f 
#define YAW_PID_SPEED_ENCODER_MAX_IOUT               0.0f 
/****************PITCH********angle*************/
#define PITCH_ANGLE_ENCODER_PID_KP                   145.0f
#define PITCH_ANGLE_ENCODER_PID_KI                   0.00f
#define PITCH_ANGLE_ENCODER_PID_KD                   0.1f
#define PITCH_PID_ANGLE_ENCODER_MAX_OUT              25.0f 
#define PITCH_PID_ANGLE_ENCODER_MAX_IOUT             0.0f 
/****************PITCH********speed*************/
#define PITCH_SPEED_ENCODER_PID_KP                   0.40f
#define PITCH_SPEED_ENCODER_PID_KI                   0.0f
#define PITCH_SPEED_ENCODER_PID_KD                   0.01f
#define PITCH_PID_SPEED_ENCODER_MAX_OUT              10.0f 
#define PITCH_PID_SPEED_ENCODER_MAX_IOUT             0.0f 




//陀螺仪控制
/****************YAW_IMU********angle*************/
#define YAW_ANGLE_IMU_PID_KP                     12.0f//0.32
#define YAW_ANGLE_IMU_PID_KI                     0.00f
#define YAW_ANGLE_IMU_PID_KD                     200.0f
#define YAW_PID_ANGLE_IMU_MAX_OUT                12000.0f
#define YAW_PID_ANGLE_IMU_MAX_IOUT               0.0f 
/****************YAW_AUTO********speed*************/
#define YAW_SPEED_IMU_PID_KP                     400.0f
#define YAW_SPEED_IMU_PID_KI                     0.00f
#define YAW_SPEED_IMU_PID_KD                     8000.00f
#define YAW_PID_SPEED_IMU_MAX_OUT                25000.0f 
#define YAW_PID_SPEED_IMU_MAX_IOUT               0.0f 
/****************PITCH_AUTO********angle*************/
#define PITCH_ANGLE_IMU_PID_KP                   1.2f//0.2
#define PITCH_ANGLE_IMU_PID_KI                   0.0f
#define PITCH_ANGLE_IMU_PID_KD                   50.0f
#define PITCH_PID_ANGLE_IMU_MAX_OUT              200.0f 
#define PITCH_PID_ANGLE_IMU_MAX_IOUT             0.0f 
/****************PITCH_AUTO********speed*************/
#define PITCH_SPEED_IMU_PID_KP                   0.25f//0.6
#define PITCH_SPEED_IMU_PID_KI                   0.003f
#define PITCH_SPEED_IMU_PID_KD                   2.8f
#define PITCH_PID_SPEED_IMU_MAX_OUT              8.0f 
#define PITCH_PID_SPEED_IMU_MAX_IOUT             0.0f 



//自瞄控制
/****************YAW_AUTO********angle*************/
#define YAW_ANGLE_AUTO_PID_KP                     15.0f//10//25
#define YAW_ANGLE_AUTO_PID_KI                     0.00f
#define YAW_ANGLE_AUTO_PID_KD                     1200.0f//1000
#define YAW_PID_ANGLE_AUTO_MAX_OUT                1000.0f 
#define YAW_PID_ANGLE_AUTO_MAX_IOUT               0.0f 
/****************YAW_AUTO********speed*************/
#define YAW_SPEED_AUTO_PID_KP                     120.0f//800
#define YAW_SPEED_AUTO_PID_KI                     2.00f//2
#define YAW_SPEED_AUTO_PID_KD                     1200.00f
#define YAW_PID_SPEED_AUTO_MAX_OUT                25000.0f 
#define YAW_PID_SPEED_AUTO_MAX_IOUT               8000.0f 
/****************PITCH_AUTO********angle*************/
#define PITCH_ANGLE_AUTO_PID_KP                   1.2f//0.7
#define PITCH_ANGLE_AUTO_PID_KI                   0.00f
#define PITCH_ANGLE_AUTO_PID_KD                   75.0f
#define PITCH_PID_ANGLE_AUTO_MAX_OUT              100.0f 
#define PITCH_PID_ANGLE_AUTO_MAX_IOUT             0.0f 
/****************PITCH_AUTO********speed*************/
#define PITCH_SPEED_AUTO_PID_KP                   0.245f//0.2
#define PITCH_SPEED_AUTO_PID_KI                   0.0035f
#define PITCH_SPEED_AUTO_PID_KD                   2.8f
#define PITCH_PID_SPEED_AUTO_MAX_OUT              10.0f 
#define PITCH_PID_SPEED_AUTO_MAX_IOUT             0.90f 




//拨弹盘
/****************TRIGGER********angle*************/
#define TRIG_ANGLE_PID_KP                  5000.0f
#define TRIG_ANGLE_PID_KI                  0.00f
#define TRIG_ANGLE_PID_KD                  0.1f
#define TRIG_PID_ANGLE_MAX_OUT             10000.0f 
#define TRIG_PID_ANGLE_MAX_IOUT            0.0f 
/****************TRIGGER********speed*************/
#define TRIG_SPEED_PID_KP                 8.0f
#define TRIG_SPEED_PID_KI                 0.001f
#define TRIG_SPEED_PID_KD                 0.0f
#define TRIG_PID_SPEED_MAX_OUT            10000.0f 
#define TRIG_PID_SPEED_MAX_IOUT           0.0f 
/****************TRIGGER_单速度********speed*************/
#define TRIG_SPEED_PID_KP_1                 10.0f
#define TRIG_SPEED_PID_KI_1                 0.000f
#define TRIG_SPEED_PID_KD_1                 0.0f




//摩擦轮
/****************FIRETION_R********speed*************/
#define FIRETION_R_SPEED_PID_KP              35.0f
#define FIRETION_R_SPEED_PID_KI              0.0f
#define FIRETION_R_SPEED_PID_KD              0.000f
#define FIRETION_R_PID_SPEED_MAX_OUT         10000.0f 
#define FIRETION_R_PID_SPEED_MAX_IOUT        0.0f 
/****************FIRETION_L********speed*************/
#define FIRETION_L_SPEED_PID_KP              35.0f
#define FIRETION_L_SPEED_PID_KI              0.0f
#define FIRETION_L_SPEED_PID_KD              0.0f
#define FIRETION_L_PID_SPEED_MAX_OUT         10000.0f 
#define FIRETION_L_PID_SPEED_MAX_IOUT        0.0f                  



#define pi_to_360 57.295779513082320876798154814105f//弧度转角度系数=180/π
void gimbal_behaviour_control_set(gimbal_mode_e *gimbal_mode,gimbal_mode_e *gimbal_mode_last,gimbal_move_t *behaviour_set);
void dm_moter_pid_all_Init(void);
void dj_moter_pid_all_Init(void);
extern fp32 filt_auto_yaw;
extern fp32 filt_auto_pitch;
extern uint8_t filt_auto_inited;
void auto_data_filter_update(void);
#endif
