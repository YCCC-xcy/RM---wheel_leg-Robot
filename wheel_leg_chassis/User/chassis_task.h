#ifndef CHASSIS_TASK
#define CHASSIS_TASK

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "pid.h"
#include "dj_motor.h"
#include "head.h"
#include "remote_control.h"
#include "user_lib.h"
#include "imu_task.h"
#include "vofa_task.h"

#define HalfAngle2Radian 0.008727f


typedef enum
{
    CHASSIS_RELAX,
		CHASSIS_STOP,
    CHASSIS_SMALL_STOOL,
    CHASSIS_LEG_BALANCE,
}chassis_mode_e;
//底盘运动数据结构体
typedef struct
{
  const Remote_Info_Typedef *chassis_RC;               //获取遥控器指针
  const fp32 *chassis_INS_angle;             //获取陀螺仪解算出的欧拉角指针
  const fp32 *chassis_INS_angle_speed;       //获取陀螺仪解算出的旋转角速度指针
	const bmi088_real_data_t *imu;
	const motor_measure_t *motor_L;
	const motor_measure_t *motor_R;
	const motor_measure_t *motor_Yaw;
  chassis_mode_e chassis_mode;               //底盘控制模式状态机
  chassis_mode_e last_chassis_mode;          //底盘上次控制模式状态机
	
	pid_type_def slip_pid;
	pid_type_def w_pid;
  first_order_filter_type_t chassis_cmd_slow_set_vx;  //使用一阶低通滤波减缓设定值

  fp32 vx;                          //底盘速度，前进为正后退为负，单位m/s
  fp32 omg;                         //底盘合成轮的角速度，单位rad/s
  fp32 vx_set;                      //底盘速度设定值，前进为正后退为负，单位m/s
  fp32 chassis_yaw_set;             //底盘yaw轴角度设定值
  fp32 delta_angle;                 //底盘yaw轴角度设定值与yaw轴角度当前值之差

  fp32 vx_max_speed;                //前进方向最大速度，单位m/s
  fp32 vx_min_speed;                //后退方向最大速度，单位m/s
  fp32 chassis_yaw;                 //底盘陀螺仪反馈的当前yaw角度
  fp32 chassis_pitch;               //底盘陀螺仪反馈的当前pitch角度
  fp32 chassis_roll;                //底盘陀螺仪反馈的当前roll角度
  fp32 chassis_yaw_speed;           //底盘陀螺仪反馈的当前yaw角速度
	fp32 chassis_pitch_speed;         //底盘陀螺仪反馈的当前pitch角速度
	fp32 chassis_roll_speed;          //底盘陀螺仪反馈的当前roll角速度
	fp32 wheel_lqr_l_out;
	fp32 wheel_lqr_r_out;
	fp32 vel;
	fp32 acc;
	fp32 body_w;
	fp32 acc_purex;
	fp32 distance;
	fp32 wheel_vel;
	fp32 wheel_w;
	fp32 controller_dt_;
	fp32 last_time;
	fp32 l_wheel_set_speed;
	fp32 r_wheel_set_speed;
	fp32 w_set;
  
  fp32 yaw_angle;
  
	DebugData pid_debug;
	float final_l_wheel_output;
	float final_r_wheel_output;
} chassis_move_t;

const DebugData* get_Debug(void);
void SpeedEstInit(); 
#endif
