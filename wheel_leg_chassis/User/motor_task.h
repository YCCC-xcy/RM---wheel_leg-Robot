#ifndef __MOTOR_TASK_H
#define __MOTOR_TASK_H

#include "main.h"
#include "bsp_fdcan.h"
#include "dj_motor.h"
#include "detect_task.h"
#include "dm_motor_drv.h"   
#include "pid.h"
#include "imu_task.h"       
#include "remote_control.h"

#define FORCE_UNIT_SCALE   120.0f  
#define TORQUE_UNIT_SCALE  120.0f


#define Angle2Radian 0.0174533f
#define rad2deg 57.295f
#define twelve2PI 0.2513272
#define L_Big_zero 11.6569386  //2
#define L_Small_zero -11.045434  //1
#define R_Big_zero 4.83272362//4
#define R_Small_zero 12.4397278

#define PI 3.1415926
#define WheelX0 0.0f
#define HalfOfPi 1.570796f
#define low_filter 0.05
#define LegPichaKp 20.0f
#define LegPichaKi 0.0f
#define LegPichaKd 0.1f
#define LegPichaMaxout 5.0f
#define LegPichaMaxIout 0.0f
#define Moter_leg_L_f 0
#define Moter_leg_L_b 1
#define Moter_leg_R_f 2
#define Moter_leg_R_b 3

#define WHEEL_MASS              0.6f    // 驱动轮质量 kg
#define WHEEL_RADIUS            0.07f  // 驱动轮半径 m
#define GRAVITY                 9.81f   // 重力加速度 m/s²

// 只有当受力小于 35N 时，才认为离地（防止误判飞车）
#define TOUCHDOWN_OFF_FORCE     -40.0f   
// 只有当受力大于 60N 时，才确认着地（防止落地瞬间的反弹导致状态跳变）
#define TOUCHDOWN_ON_FORCE      	10.0f   

#define DEBOUNCE_THRESHOLD     30      // 去抖计数阈值

//物理参数宏定义
#define RB_M        17.716f    // 机体质量 (kg)
#define RB_M_LEG    0.894f    // 腿部总质量 (kg)
#define RB_L1       0.215f    // 大腿长 (m)
#define RB_L2       0.258f    // 小腿长 (m)
#define RB_LC       0.526f // 质心高度 (m)
#define RB_CX       0.00f    // 质心X偏置 (m)
#define RB_CY       RB_LC    // 质心Y偏置 (m)
// 派生参数
#define RB_M1       (RB_M_LEG * 0.5f)
#define RB_M2       (RB_M_LEG * 0.5f)
#define RB_L1B      (RB_L1 / 2.0f)
#define RB_L2B      (RB_L2 / 2.0f)

#define DEG2RAD(x)  ((x) * PI / 180.0f)
#define RAD2DEG(x)  ((x) * 180.0f / PI)

typedef struct 
{
    // 参数 (Tuning Parameters)
    float ki;                   // 积分增益 (建议 0.01 ~ 0.1)
    float max_pitch_rad;        // 输出最大角度限制 (例如 0.15 rad)
    float integration_limit;    // 积分项本身的限幅 (防止倒地后数值爆炸)
    float velocity_threshold;   // 进入校准模式的速度阈值 (例如 0.05 m/s)
    // 状态 (Internal State)
    float integrator;           // 积分累加值 (即学到的重心偏置)
} AdaptivePitch_t;

//离地状态枚举 
typedef enum 
{
    TD_STATE_GROUNDED = 0,      // 着地状态
    TD_STATE_AIRBORNE,          // 离地状态
} touchdown_state_t;

// 离地检测结果 
typedef struct 
{
    touchdown_state_t state;            // 当前状态(整车是否离地)
    touchdown_state_t left_state;       // [新增] 左腿状态
    touchdown_state_t right_state;      // [新增] 右腿状态
    float left_wheel_support_force;     // 左轮支持力 N
    float right_wheel_support_force;    // 右轮支持力 N
    uint32_t state_change_time;         // 状态变化时间戳
    uint32_t debounce_counter;          // 去抖计数器
} touchdown_result_t;
 
typedef enum
{
	LEG_RELAX,
	LEG_STOP,
	WHEEL_LEG,
	SMALL_BALANCE,
}leg_mode_e;

typedef struct 
{
    float mass;       // 腿部总质量 (kg)
    float l_k[3];     // l_com 拟合系数 (c0*L^2 + c1*L + c2)
    float e_k[3];     // e_off 拟合系数 (c0*L^2 + c1*L + c2)
} Leg_Params_t;


typedef struct 
{
	float angle;
	float w;		
	float yaw;	
	
	float creep_w; 		
	float creep_yaw;	
	float len;		
	float lenUpFlag;
	float lenDownFlag;
	float spinw;
}aim_t;


typedef struct 
{
	float vecX, vecY;
}VecData_t;


typedef struct
{
	float s1, s2, s3, s4;
	float x, y;
	motor_t *motor_1;   
	motor_t *motor_2;
	float LofBig, LofSmall, LofP;
	float vx, vy;
	float Len;
	float Angle;
	float VofLen, WofAngle;
	float sina, cosa;
	float Fx, Fy;
	float last_VofLen;
	VecData_t VData;
	int l_turn_flag;
	int r_turn_flag;
	float l_last_pos;
	float r_last_pos;
	float xa,xb,ya,yb;
	float M,N,A,B,C,SQ;
	float A2,B2;
	float FT_pole_X;
	float FT_pole_Y;
	float FT_body_X;
	float FT_body_Y;

}LEGData_t;

typedef struct 
{
    float L_thigh;      // 大腿长度 (m)
    float L_shank;      // 小腿长度 (m)
    float r1_x;         // 大腿侧安装点沿轴距离 (m)
    float r1_y;         // 大腿侧安装点垂直偏置 (m, 绝对值)
    float r2;           // 小腿侧安装点距离 (m)
    float F_gas;        // 气弹簧恒力 (N)  
    // 缓存常用计算项以加速 (L^2 + L^2)
    float _Lt2_plus_Ls2; 
    float _2_Lt_Ls;
} GasSpringConfig;

typedef struct
{
	const Remote_Info_Typedef *Leg_RC; 
	aim_t aim_set;

	leg_mode_e Leg_mode;
	LEGData_t LEG_of_L;
	LEGData_t LEG_of_R;
	
	pid_type_def LegRollPosPid;
	pid_type_def LegRollSpeedPid;
	pid_type_def LegPichaPid;
	pid_type_def Leg_Len_distance_Pid_L;
	pid_type_def Leg_Len_distance_Pid_R;
	pid_type_def Leg_Len_resolve_Pid_R;
	pid_type_def Leg_Len_resolve_Pid_L;

	pid_type_def LegRollStabilizePid; 

	pid_type_def recover_pitch_pid;

	float aim_vel;
	float aim_w;
	float aim_angle;
	float aim_dist;
	float aimlenL;
	float aimlenR;	
	
	float FRoll;
	float FT;
	float FTL;
	float FTR;
	
	float FN;
	
	float LenKp_R;
	float LenKp_L;
	float LenKd;
	float relative_len;
	float if_angle_out_of_control;
	
	touchdown_result_t touchdown_status; // 离地检测状态
	
	GasSpringConfig spring_l;
	GasSpringConfig spring_r;
	
	float Spring_F[2];
	float Len_gap[2];
}LegAllDate_t;
 
 
typedef struct// 机体状态参数结构体
{
    const float*roll_angle;                // 翻滚角指针
    const bmi088_real_data_t *bmi088_data; // IMU数据指针
    float wheelDisplacement;               // 轮子位移
    float uprightRodAngle_L;               // 左腿竖直杆角度
    float uprightRodAngle_R;               // 右腿竖直杆角度
    float uprightRodAngle;                 // 竖直杆角度
	float average_LegAngle;
	float average_LegLen;
    float bodyTiltAngle;                   // 机体俯仰角
    float rodRelativeToBodyAngle;          // 竖直杆相对机体角度

    float wheelSpeed;                      // 轮子速度
    float uprightRodAngularSpeed_L;        // 左腿竖直杆角速度
    float uprightRodAngularSpeed_R;        // 右腿竖直杆角速度
    float uprightRodAngularSpeed;          // 竖直杆角速度
    float bodyTiltAngularSpeed;            // 机体俯仰角速度
    float rodRelativeToBodyAngularSpeed;   // 竖直杆相对机体角速度
    
    float klm_angle_w,klm_speed_wl,klm_speed_wr; // 卡尔曼滤波: 角度, 左轮速, 右轮速
    
    float bat_volte;                       // 电池电压
    float LEG_L_angle_1,LEG_L_angle_2;     // 左腿关节1和关节2的角度
    float LEG_R_angle_1,LEG_R_angle_2;     // 右腿关节1和关节2的角度
    float kalman_vel;                      // 卡尔曼滤波速度
    float kalman_acc;                      // 卡尔曼滤波加速度
		float kalman_dist;
		float kalman_w;
		
	
}BodyData_t;


typedef struct 
{
    float desired_pitch_deg; // 用户期望倾角 (如速度环输出)
    float current_pitch_deg; // IMU 实测倾角
    float leg_length_m;      // 当前腿长
    float output_leg_angle;  // [输出] 目标腿部角度 (弧度)
} ControlData_t;


// 函数声明
void InverseKinematics(float L, float *alpha, float *beta);
float CalculateExactTheta(float phi, float L);
float CalculateLinearSlope(float phi_ref, float L);
void Robot_Balance_Controller(ControlData_t *data);
float limit_velocity_by_friction_circle(float v_desired, float w_desired, float* v_limited, float* w_limited);
float AdaptivePitch_Update(AdaptivePitch_t *ap, float cmd_vel, float real_vel, float dt);
void K_calc(float l_r, float l_l);

extern uint8_t ControlMode;
#endif 
