#include "chassis_task.h"
#include "chassis_behaviours.h"
#include "dj_motor.h" // 新增
#include "imu_task.h"
#include "motor_task.h"
#include "Kalman_filter.h"
#include "bsp_dwt.h"
#include "usbd_cdc_if.h" // 添加USB CDC头文件
#include <stdio.h>       // 添加stdio.h以使用sprintf
#include <string.h>      // [新增] 用于 memset
#include "update.h"
#include "vofa_task.h"
#include "bsp_fdcan.h"
#include "stm32h7xx_hal_fdcan.h"
#include "communicate_task.h"
#include "power_ctrl.h" 

static void Debug_get_data(void);
extern motor_t motor[num];
extern LegAllDate_t Leg_data;
// #define rpm2v 0.000523598
#define rpm2v 0.000453598
#define rc2m 0.000757   //0.5/660

/* ----------------------------------------------------------------
 *电机参数宏 — 减速比相关
 * 如果以后改了减速比, 只需修改 WHEEL_GEAR_RATIO 这一个值
 * ---------------------------------------------------------------- */
#define WHEEL_GEAR_RATIO    14.0f           /* 减速比 1:14              */
#define RPM_TO_RAD_S        (3.14159265f / 30.0f)  /* rpm → rad/s 系数  */
/* 输出轴角速度 (rad/s) = motor_rpm * RPM_TO_RAD_S
 * 注意: M3508反馈的rpm已经是减速后的转速, 直接乘系数即可
 * 如果你的电机反馈的是减速前转速, 则需要再除以 WHEEL_GEAR_RATIO    */

static void Chassis_init(void);
static void chassis_set_mode(chassis_move_t *chassis_move_mode);
static void chassis_feedback_update(chassis_move_t *chassis_move_update);
static void chassis_set_contorl(chassis_move_t *chassis_move_control);
static void chassis_mode_change_control_transit(chassis_move_t  *chassis_move_transit);
static void update_vel_acc(chassis_move_t *chassis_move_update);
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
void slip_cheak(void);
void wheel_vel_set(chassis_move_t *chassis_move_update);
extern motor_measure_t yaw_motor,wheel_motor[2];
kF_t kf;
extern BodyData_t body_data;
chassis_move_t chassis_move;
// buzzer_t *buzzer;
//foot_control_t foot;
extern motor_t motor[num];
extern float recover_cnt;
SCurveFilter_t scurve;
 /*功率控制器实例
 * ================================================================ */
PowerCtrl_t g_power_ctrl;

/* ================================================================
 *  运行时功率控制开关
 * 0 = 关闭功率环 (仅靠编译期 POWER_CTRL_ENABLE 不够灵活)
 * 1 = 开启功率环
 * 注意: 此开关只有在 POWER_CTRL_ENABLE=1 时才有实际效果
 * ================================================================ */
uint8_t g_power_ctrl_runtime_enable = 1;  /* 默认开启, 改为0可随时关闭 */

/* ================================================================
 *  对外接口: 供其他模块调用
 * ================================================================ */

/**
 * @brief 运行时设置功率控制开关
 * @param enable  1=开启功率环, 0=关闭功率环
 */
void PowerCtrl_SetRuntimeEnable(uint8_t enable)
{
    g_power_ctrl_runtime_enable = enable ? 1u : 0u;
}

/**
 * @brief 运行时设置功率上限
 * @param max_power  功率上限 (W), 范围 [POWER_MIN_LIMIT, 999]
 */
void PowerCtrl_SetUserMaxPower(float max_power)
{
    PowerCtrl_SetMaxPower(&g_power_ctrl, max_power);
}

/**
 * @brief 获取当前功率状态 (供调试/vofa使用)
 */
const PowerStatus_t* PowerCtrl_GetCurrentStatus(void)
{
    return PowerCtrl_GetStatus(&g_power_ctrl);
}
void chassis_task(void const * argument)
{
    Chassis_init();
	osDelay(3000);
    for(;;) {

	  if(Leg_data.Leg_RC->rc_lost==1&&gimbal_data.key_err==1)
		{
			vTaskDelay(1);
			CAN_cmd_wheel(0,0);
			vTaskDelay(1);
		}
    if(Leg_data.Leg_RC->rc_lost	==0&&gimbal_data.key_err==0)
		{
			vTaskDelay(1);
			CAN_cmd_wheel(0,0);
			vTaskDelay(1);
		}
		chassis_set_mode(&chassis_move);
    chassis_mode_change_control_transit(&chassis_move);
    chassis_feedback_update(&chassis_move);
		update_vel_acc(&chassis_move);
		slip_cheak();
    chassis_set_contorl(&chassis_move);
		Debug_get_data();
	  vTaskDelay(1);
    }
				
}

void wheel_vel_set(chassis_move_t *chassis_move_update){
	chassis_move_update->vx_set += Leg_data.Leg_RC->rc.ch[3] * 0.00001; // 100*0.00001 = 0.01 /1s 0.1m/s
	chassis_move_update->w_set += Leg_data.Leg_RC->rc.ch[2] * 0.00001; // 100*0.00001 = 0.01 /1s 0.1m/s
	
	
	if(fabs(Leg_data.Leg_RC->rc.ch[2]) < 20)
        if(fabs(chassis_move_update->w_set) < 0.01)
            chassis_move_update->w_set = 0;
        else
		chassis_move_update->w_set -= chassis_move_update->w_set/fabs(chassis_move_update->w_set) * 0.01;
	
	
	if(fabs(Leg_data.Leg_RC->rc.ch[3]) < 20)
        if(fabs(chassis_move_update->vx_set) < 0.01)
            chassis_move_update->vx_set = 0;
        else
		chassis_move_update->vx_set -= chassis_move_update->vx_set/fabs(chassis_move_update->vx_set) * 0.01;



    if(fabs(chassis_move_update->w_set) > 1.5)
        chassis_move_update->w_set = chassis_move_update->w_set/fabs(chassis_move_update->w_set) * 1.5;
	if(fabs(chassis_move_update->vx_set) > 1.5)
        chassis_move_update->vx_set = chassis_move_update->vx_set/fabs(chassis_move_update->vx_set) * 1.5;	

	chassis_move_update->l_wheel_set_speed = chassis_move_update->vx_set + chassis_move_update->w_set/2 * 0.464;
	chassis_move_update->r_wheel_set_speed = chassis_move_update->vx_set - chassis_move_update->w_set/2 * 0.464;
}

// 过程噪声 Q (对模型的信任度)
float VEL_PROCESS_NOISE   = 0.001;  // 速度模型本身是比较准的
float ACC_PROCESS_NOISE   = 4.0;    // 加速度会变，但也没那么夸张
float GYRO_PROCESS_NOISE  = 0.001;

// 测量噪声 R (对传感器的信任度)
float VEL_MEASURE_NOISE   = 0.8;    // 正常工况下，轮速计噪声较大
float ACC_MEASURE_NOISE   = 0.2;    // IMU加速度也有噪声
float GYRO_MEASURE_NOISE  = 0.0001;

// 自适应参数
const float VEL_MEASURE_NOISE_SLIP = 1500.0f; // R惩罚: 告诉滤波器轮速计不可信//100
const float VEL_PROCESS_NOISE_SLIP = 0.001f; // Q惩罚: 告诉滤波器速度状态本身已极不稳定//0.001
const float residual_threshold = 0.4f;      // 速度残差阈值 (m/s)，根据调试确定//0.1

void SpeedEstInit() {
  KF_Init(&kf, 3, 0, 3); 
  float F[3*3] = {1, 0.001, 0,
                0, 1,     0,
                0, 0,     1};
  float Q[3*3] = {
        VEL_PROCESS_NOISE, 0, 0,
        0, ACC_PROCESS_NOISE, 0,
        0, 0, GYRO_PROCESS_NOISE
    };
  // R矩阵改为3x3
  float R[3*3] = {
        ACC_MEASURE_NOISE, 0, 0,
        0, GYRO_MEASURE_NOISE, 0,
        0, 0, VEL_MEASURE_NOISE
    };
  float P[3*3] = {
        0.1, 0, 0,    // v_x的初始不确定性
        0, 0.1, 0,    // a_x的初始不确定性
        0, 0, 0.1     // ω_body的初始不确定性
    };
  // H矩阵改为3x3
  float H[3*3] = {0, 1, 0,   // 观测1 (acc)  -> 状态2 (acc)
                  0, 0, 1,   // 观测2 (gyro) -> 状态3 (w)
                  1, 0, 0};  // 观测3 (vel)  -> 状态1 (vel)
  memcpy(kf.F_data, F, sizeof(F));
  memcpy(kf.Q_data, Q, sizeof(Q));
  memcpy(kf.R_data, R, sizeof(R));
  memcpy(kf.P_data, P, sizeof(P));
  memcpy(kf.H_data, H, sizeof(H));
}

float dist_l=0,dist_r=0;

static float xhat_last[3] = {0.0f, 0.0f, 0.0f};

//打滑状态标志位
static bool_t is_slipping = false;

#define SLIP_ENTER_CONFIRM_COUNT 20  // 进入打滑的阈值，反应要快
#define SLIP_EXIT_CONFIRM_COUNT  25 // 退出打滑的阈值，恢复要稳

static uint16_t slip_enter_counter = 0; // 用于确认进入打滑的计数器
static uint16_t slip_exit_counter = 0;  // 用于确认退出打滑的计数器
float vel_residual=0;
float left_w_wheel=0,right_w_wheel=0;

void update_vel_acc(chassis_move_t *chassis_move_update){
    // wheel_vel_set(chassis_move_update);
    static uint32_t last_time = 0;
    static fp32 real_time = 0;
    // 用于轮速低通滤波的静态变量
    static float filtered_wheel_vel = 0.0f;
    // 低通滤波系数 alpha 
    const float WHEEL_VEL_LPF_ALPHA = 1.0f;

    real_time = DWT_GetDeltaT(&last_time); // 传入指针，返回距离上次的秒数
    if(real_time>0.1)return;
    chassis_move_update->controller_dt_ = real_time;
    left_w_wheel = chassis_move_update->motor_L->rpm * rpm2v;
    right_w_wheel = -chassis_move_update->motor_R->rpm * rpm2v;
    chassis_move_update->wheel_vel = (left_w_wheel + right_w_wheel) / 2;

    //对轮速进行低通滤波
    filtered_wheel_vel = WHEEL_VEL_LPF_ALPHA * chassis_move_update->wheel_vel + (1.0f - WHEEL_VEL_LPF_ALPHA) * filtered_wheel_vel;

    chassis_move_update->acc_purex = chassis_move_update->imu->accel[1] - 9.81f * sinf(chassis_move_update->imu->INS_angle[2] * Angle2Radian);
  
    kf.MeasuredVector[0] = chassis_move_update->acc_purex;
    kf.MeasuredVector[1] = chassis_move_update->imu->gyro[2];
    //使用滤波后的轮速作为卡尔曼滤波器的测量值
    kf.MeasuredVector[2] = filtered_wheel_vel;

    kf.F_data[1] = chassis_move_update->controller_dt_;

    // 1. 手动计算先验估计和残差
    float vel_prior = xhat_last[0] + xhat_last[1] * chassis_move_update->controller_dt_;
    vel_residual = kf.MeasuredVector[2] - vel_prior;
    // 2. 双向计数器逻辑，用于设置 is_slipping 标志位
    if (fabsf(vel_residual) > residual_threshold)
    {
        // 残差异常
        slip_exit_counter = 0; // 重置退出计数器
        if (!is_slipping)
        {
            slip_enter_counter++;
            //  使用新的进入阈值
            if (slip_enter_counter >= SLIP_ENTER_CONFIRM_COUNT)
            {
                is_slipping = true; // 确认进入打滑状态
            }
        }
    }
    else
    {
        // 残差正常
        slip_enter_counter = 0; // 重置进入计数器
        if (is_slipping)
        {
            slip_exit_counter++;
            // [修改] 使用新的退出阈值
            if (slip_exit_counter >= SLIP_EXIT_CONFIRM_COUNT)
            {
                is_slipping = false; // 确认退出打滑状态
            }
        }
    }    // 3. 根据 is_slipping 标志位来动态调整Q和R矩阵
    if (is_slipping)
    {
        // 处于打滑状态，使用惩罚参数
        kf.R_data[8] = VEL_MEASURE_NOISE_SLIP;
        kf.Q_data[0] = VEL_PROCESS_NOISE_SLIP;
    }
    else
    {
        // 处于正常状态，使用常规参数
        kf.R_data[8] = VEL_MEASURE_NOISE;
        kf.Q_data[0] = VEL_PROCESS_NOISE;
    }

    // 4. 调用卡尔曼滤波函数
    Kalman_Filter_Update(&kf);

    // 5. 保存本轮的最终结果，供下一轮计算先验估计使用
    memcpy(xhat_last, kf.xhat_data, sizeof(xhat_last));
    
    chassis_move_update->vel = -kf.xhat_data[0];
    chassis_move_update->acc = kf.xhat_data[1];
  chassis_move_update->body_w = kf.xhat_data[2];
  chassis_move_update->distance += chassis_move_update->vel * chassis_move_update->controller_dt_;

  // 滤波系数 alpha (0 < alpha < 1)，alpha越小滤波越强，延迟越大
  const float vel_lpf_alpha = 1.0f; 
  const float dist_lpf_alpha = 1.0f;

  // 对速度进行低通滤波
  // kf.xhat_data[0] 是卡尔曼滤波器的当前速度输出
  body_data.kalman_vel = vel_lpf_alpha * kf.xhat_data[0] + (1.0f - vel_lpf_alpha) * body_data.kalman_vel;

  body_data.kalman_acc = kf.xhat_data[1]; // 加速度通常不需要额外滤波
  body_data.kalman_w = kf.xhat_data[2];
    
  // 使用滤波后的速度进行位移积分
  float current_dist_raw = body_data.kalman_dist + body_data.kalman_vel * chassis_move_update->controller_dt_;
  // 对位移进行低通滤波
  body_data.kalman_dist = dist_lpf_alpha * current_dist_raw + (1.0f - dist_lpf_alpha) * body_data.kalman_dist;

}
float sp=1.0,sp_k=1.0,sp_flag;
void slip_cheak(void)
{	
    if(is_slipping
//		&&Leg_data.touchdown_status.left_state!=TD_STATE_AIRBORNE
//		&&Leg_data.touchdown_status.right_state!=TD_STATE_AIRBORNE
	){sp_flag=1;
        // 进入打滑模式，参数立即降级
        Leg_data.aim_dist=0;
		body_data.kalman_dist=0;
        sp=1;
        sp_k=0.8;
    }
    else {
		sp=1.0;
		sp_k=1.0;
		if(sp_flag){
		Leg_data.aim_dist=0;
		body_data.kalman_dist=0;
		sp_flag=0;}
    }
}
extern float td;

void Chassis_init()
{
    SpeedEstInit();
    static float slip_pid[3] = {2500, 0, 100};
		static float w_pid[3] = {100,0,10};
//    chassis_move.chassis_RC = get_remote_control_point();
    // buzzer = get_buzzer_effect_point();
    chassis_move.chassis_INS_angle = get_imu_angle_point();
	chassis_move.chassis_RC = get_remote_control_point();
	chassis_move.imu = get_imu_data_point();
    // 适配大疆轮电机
    chassis_move.motor_L = &wheel_motor[0];
    chassis_move.motor_R = &wheel_motor[1];

    PID_init(&chassis_move.slip_pid, PID_POSITION, DATA_NORMAL, slip_pid, 10000, 0);
    PID_init(&chassis_move.w_pid,PID_POSITION,DATA_NORMAL,slip_pid,5000,0);
		chassis_move.yaw_angle=motor_ecd_to_angle_change(yaw_motor.ecd,7405);
		
    SCurveFilter_Init(&scurve,0.001,2.5,6,40);
	
    PowerCtrl_Init(&g_power_ctrl,
                   POWER_MAX_DEFAULT,
                   POWER_K1_DEFAULT,
                   POWER_K2_DEFAULT,
                   POWER_K3_DEFAULT);
	PowerCtrl_SetUserMaxPower(80.0f);
		
}
static void chassis_set_mode(chassis_move_t *chassis_move_mode)
{
    if (chassis_move_mode == NULL)
    {
        return;
    }
    //in file "chassis_behaviour.c"
    chassis_behaviour_mode_set(chassis_move_mode);
}

/*------------------------------------------------------*/	
/*                  底盘模式切换数据处理                 */	
/*------------------------------------------------------*/	

static void chassis_mode_change_control_transit(chassis_move_t  *chassis_move_transit)
{
    if (chassis_move_transit == NULL)
    {
        return;
    }
    	//对比前后模式，确保模式已经被切换
    if (chassis_move_transit->last_chassis_mode == chassis_move_transit->chassis_mode)
    {
        return;
    }
    //保留本次模式给上一次
		// buzzer->sound_effect=B_B_;
    chassis_move_transit->last_chassis_mode = chassis_move_transit->chassis_mode;
}

static void chassis_feedback_update(chassis_move_t *chassis_move_update)
{
    if (chassis_move_update == NULL)
    {
        return;
    }

    // 适配大疆轮电机反馈
    float NowSpeed_l = chassis_move_update->motor_L->rpm;
    float NowSpeed_r = chassis_move_update->motor_R->rpm ;
    float NowAngle = -chassis_move_update->motor_L->ecd + chassis_move_update->motor_R->ecd;
    chassis_move_update->chassis_yaw_speed = chassis_move_update->motor_L->rpm + chassis_move_update->motor_R->rpm;
	
    body_data.bodyTiltAngle = chassis_move.imu->INS_angle[2] * Angle2Radian;
    body_data.bodyTiltAngularSpeed = chassis_move.imu->gyro[0];

    body_data.klm_angle_w = -(NowAngle * HalfAngle2Radian + (body_data.uprightRodAngle_L+body_data.uprightRodAngle_R)/2);
    body_data.klm_speed_wl = NowSpeed_l * rpm2v;
    body_data.klm_speed_wr = -NowSpeed_r * rpm2v;
	
		chassis_move.yaw_angle=motor_ecd_to_angle_change(yaw_motor.ecd,7405);
		
	  SCurveFilter_Update(&scurve,chassis_move.vx_set,&body_data.kalman_vel,&body_data.kalman_acc);
}

/**
  * @brief          set chassis control target-point, movement control value is set by "chassis_behaviour_control_set".
  * @param[out]     chassis_move_update: "chassis_move" valiable point
  * @retval         none
  */
/**                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  
  * @brief          设置底盘控制目标值, 运动控制值是通过chassis_behaviour_control_set函数设置的
  * @param[out]     chassis_move_update:"chassis_move"变量指针.
  * @retval         none
  */
fp32 Yaw_iq;
#define LimitMax_lqr(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }
#define offset 50
//240
const float MatKWheel_L = 2500.0f;  //348
const float MatKWheel_R = 2500.0f;  //3248
float I_l=0,I_r=0;//250,
float ak=0,ad=0;
extern float LqrMatK[4][10];
float target_body_angle_picth = 0;
float angle_Kp,angle_Ki;
static float ClipFloat_limit(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}
float vel_integrator;
extern ControlData_t balance_ctrl_L;
extern ControlData_t balance_ctrl_R;
extern float adaptive_pitch_offset;
extern float n;
int fg_1=0,fg_2=0;
float a1=0,a2=0,a3=0,a4=0;
float slip_fd_l=0,slip_fd_r=0,w_fd=0;
extern float td_l,td_r;
float yaw_error=0;
extern float recover_flag;
extern uint8_t leg_mode;
extern uint8_t wheel_mode;
extern uint8_t chassis_mode;
            float debug_T = 0; // 看看算出来的力矩是多少牛米？
            float debug_W = 0; 

float raw_power = 0.0f;
static void chassis_set_contorl(chassis_move_t *chassis_move_control)
{
    if (chassis_move_control == NULL)
    {
        return;
    }
    float left_wheel_hp_v=body_data.kalman_vel - body_data.kalman_w * 0.232f; // 0.232f是半轮距
    float right_wheel_hp_v=body_data.kalman_vel + body_data.kalman_w * 0.232f;
	slip_fd_l=PID_calc(&chassis_move.slip_pid, (left_w_wheel -  left_wheel_hp_v*td_l), 0)*td_r*td_l;
	slip_fd_r=PID_calc(&chassis_move.slip_pid, (right_w_wheel- right_wheel_hp_v*td_r), 0)*td_r*td_l;
	if(fabs(Leg_data.aim_w)>0.3)
		w_fd=PID_calc(&chassis_move.w_pid, (fabs(left_w_wheel)-fabs(right_w_wheel)), 0)*td_r*td_l*sp;
	else
		w_fd=0;
		
    if(fabs(body_data.kalman_vel) < 0.1f && fg_1 == 1) {
        Leg_data.aim_dist = 0;
        body_data.kalman_dist = 0;
        fg_1 = 0;
    }
    else if (fabs(Leg_data.aim_vel) > 0.1f) {fg_1 = 1;}
    
    if(fabs(Leg_data.aim_w) < 0.5f && fg_2 == 1) {
        Leg_data.aim_angle =  body_data.bmi088_data->INS_angle[0]*Angle2Radian;// body_data.bmi088_data->INS_angle[0]
        fg_2 = 0;
    }
    else if (fabs(Leg_data.aim_w) > 0.5f&&fg_2 == 0) {fg_2 = 1;} 

	  yaw_error = Leg_data.aim_angle - body_data.bmi088_data->INS_angle[0]*Angle2Radian;
    if (yaw_error > PI)  yaw_error -= 2 * PI;
    if (yaw_error < -PI) yaw_error += 2 * PI;
	  if(yaw_error>0.3)   yaw_error=0.45;
    if(yaw_error<-0.3)  yaw_error=-0.45;  
        
    float left_speed_term = (
          (Leg_data.aim_vel - body_data.kalman_vel) * LqrMatK[0][1] 
        + (Leg_data.aim_dist - body_data.kalman_dist) * LqrMatK[0][0] 
    ) * MatKWheel_L * sp * td_l;

    float right_speed_term = (
          (Leg_data.aim_vel - body_data.kalman_vel) * LqrMatK[1][1] 
        + (Leg_data.aim_dist - body_data.kalman_dist) * LqrMatK[1][0] 
    ) * MatKWheel_R * sp* td_r;

    float left_yaw_term = (
          yaw_error * LqrMatK[0][2]
        + (Leg_data.aim_w - body_data.bmi088_data->gyro[2]) * LqrMatK[0][3] 
    ) * MatKWheel_L * sp* td_l;

    float right_yaw_term = (
          yaw_error * LqrMatK[1][2] 
        + (Leg_data.aim_w - body_data.bmi088_data->gyro[2]) * LqrMatK[1][3] 
    ) * MatKWheel_R * sp * td_r;

    float left_balance_term = (
          (0.00f - body_data.bodyTiltAngle) * LqrMatK[0][8]
        + (0.0f - body_data.bodyTiltAngularSpeed) * LqrMatK[0][9] 
        + (0.00f - body_data.uprightRodAngle_L) * LqrMatK[0][4] 
        + (0.0f - body_data.uprightRodAngularSpeed_L) * LqrMatK[0][5]
        + (0.0f - body_data.uprightRodAngle_R) * LqrMatK[0][6] 
        + (0.0f - body_data.uprightRodAngularSpeed_R) * LqrMatK[0][7] 
    ) * MatKWheel_L * sp_k * td_l;

    float right_balance_term = (
          (0.00f - body_data.bodyTiltAngle) * LqrMatK[1][8] 
        + (0.0f - body_data.bodyTiltAngularSpeed) * LqrMatK[1][9] 
        + (0.00f - body_data.uprightRodAngle_R) * LqrMatK[1][6] 
        + (0.0f - body_data.uprightRodAngularSpeed_R) * LqrMatK[1][7] 
        + (0.0f - body_data.uprightRodAngle_L) * LqrMatK[1][4] 
        + (0.0f - body_data.uprightRodAngularSpeed_L) * LqrMatK[1][5] 
    ) * MatKWheel_R * sp_k * td_r;

    float left_scalable_term = left_speed_term + left_yaw_term;
    float right_scalable_term = right_speed_term + right_yaw_term;
    float left_fixed_term = left_balance_term - slip_fd_l - w_fd;
    float right_fixed_term = right_balance_term - slip_fd_r + w_fd;

    chassis_move_control->wheel_lqr_l_out = left_fixed_term + left_scalable_term;
    chassis_move_control->wheel_lqr_r_out = right_fixed_term + right_scalable_term;

    a1=(Leg_data.aim_vel - body_data.kalman_vel) *LqrMatK[0][1];
    a2=(Leg_data.aim_dist - body_data.kalman_dist) * LqrMatK[0][0];
    a3=(0.0 - body_data.uprightRodAngle_L)  *LqrMatK[0][4];
    a3=(0.00- body_data.bodyTiltAngle)  * LqrMatK[0][8];

    LimitMax_lqr(chassis_move_control->wheel_lqr_l_out,12000);
    LimitMax_lqr(chassis_move_control->wheel_lqr_r_out,12000);
    if (recover_flag == 3)
    {
        recover_cnt++;
    LimitMax_lqr(chassis_move_control->wheel_lqr_l_out,6500);
    LimitMax_lqr(chassis_move_control->wheel_lqr_r_out,6500);
//        // 你的逻辑：腿长大于20且时间未到时，关闭轮子 (即只有腿短时才允许开轮子)
//        if(Leg_data.LEG_of_R.Len > 20 && Leg_data.LEG_of_L.Len > 20)
//        {
//            CAN_cmd_wheel(0, 0);
//            return; // 直接返回，不发送后面的控制指令
//        }

//        // 超时切换到正常状态 4
        if(recover_cnt >= 200){
            recover_flag = 4;
            recover_cnt = 0;
        }
    }
    




  if(ControlMode==1)//key
    {
    if(chassis_mode==0)
		{
			chassis_move_control->wheel_lqr_l_out=0;
			chassis_move_control->wheel_lqr_r_out=0;	
		}
	  }
	else
	{		
		if (Leg_data.Leg_RC->rc.s[1]!=1)
		{
			chassis_move_control->wheel_lqr_l_out=0;
			chassis_move_control->wheel_lqr_r_out=0;	
		}	
	}

    if (chassis_move_control->wheel_lqr_l_out == 0.0f &&
        chassis_move_control->wheel_lqr_r_out == 0.0f)
    {
        left_fixed_term = 0.0f;
        right_fixed_term = 0.0f;
        left_scalable_term = 0.0f;
        right_scalable_term = 0.0f;
    }

       if(Leg_data.if_angle_out_of_control == false
         && body_data.uprightRodAngle_L < 1.0
         && body_data.uprightRodAngle_R < 1.0)
    {
#if POWER_CTRL_ENABLE
        if (g_power_ctrl_runtime_enable)
        {
            float left_omega = (chassis_move_control->motor_L->rpm * RPM_TO_RAD_S)/14;
            float right_omega = (-chassis_move_control->motor_R->rpm * RPM_TO_RAD_S)/14;
            float left_fixed_output = -left_fixed_term;
            float left_scalable_output = -left_scalable_term;
            float right_fixed_output = right_fixed_term;
            float right_scalable_output = right_scalable_term;
            float max_power = g_power_ctrl.user_max_power;
            float raw_left_output = -chassis_move_control->wheel_lqr_l_out;
            debug_T = raw_left_output * OUTPUT_TO_TORQUE;
            debug_W = left_omega; 
            float raw_right_output = chassis_move_control->wheel_lqr_r_out;
                  raw_power = EstimateChassisPower(&g_power_ctrl,
                                                  -raw_left_output,
                                                  raw_right_output,
                                                  left_omega,
                                                  right_omega);
            float scale = 1.0f;
            float final_left_output;
            float final_right_output;

#if ENERGY_LOOP_ENABLE
            max_power = ClipFloat_limit(g_power_ctrl.user_max_power,
                                        g_power_ctrl.base_max_power,
                                        g_power_ctrl.full_max_power);
#endif

            if (raw_power > max_power)
            {
                scale = SolvePowerScale(&g_power_ctrl,
                                        -left_fixed_output,
                                        -left_scalable_output,
                                        right_fixed_output,
                                        right_scalable_output,
                                        left_omega,
                                        right_omega,
                                        max_power);
                    if (scale < 0.2f) scale = 0.2f;                    
            }

            final_left_output = left_fixed_output + scale * left_scalable_output;
            final_right_output = right_fixed_output + scale * right_scalable_output;
            final_left_output = ClipFloat_limit(final_left_output, -16000.0f, 16000.0f);
            final_right_output = ClipFloat_limit(final_right_output, -16000.0f, 16000.0f);

            g_power_ctrl.status.sum_power_cmd = raw_power;
            g_power_ctrl.status.max_power_limited = max_power;
            g_power_ctrl.status.estimated_power = EstimateChassisPower(&g_power_ctrl,
                                                                       -final_left_output,
                                                                       final_right_output,
                                                                       left_omega,
                                                                       right_omega);
            g_power_ctrl.status.effective_power = (-final_left_output * OUTPUT_TO_TORQUE * left_omega) +
                                                  (final_right_output * OUTPUT_TO_TORQUE * right_omega);
            g_power_ctrl.status.power_loss = g_power_ctrl.status.estimated_power -
                                             g_power_ctrl.status.effective_power;
            g_power_ctrl.status.k1 = g_power_ctrl.k1;
            g_power_ctrl.status.k2 = g_power_ctrl.k2;
            g_power_ctrl.status.k3 = g_power_ctrl.k3;
            chassis_move_control->final_l_wheel_output = final_left_output;
            chassis_move_control->final_r_wheel_output = final_right_output;

//             CAN_cmd_wheel(final_left_output, final_right_output);
            chassis_move_control->final_l_wheel_output = -chassis_move_control->wheel_lqr_l_out;
            chassis_move_control->final_r_wheel_output =  chassis_move_control->wheel_lqr_r_out;
            CAN_cmd_wheel(-chassis_move_control->wheel_lqr_l_out,
                          chassis_move_control->wheel_lqr_r_out);
        }
        else
#endif
        {
            chassis_move_control->final_l_wheel_output = -chassis_move_control->wheel_lqr_l_out;
            chassis_move_control->final_r_wheel_output =  chassis_move_control->wheel_lqr_r_out;
            CAN_cmd_wheel(-chassis_move_control->wheel_lqr_l_out,
                          chassis_move_control->wheel_lqr_r_out);
        }
        }
    }
    


extern float  jump_flag,jump_force;
static void Debug_get_data(void)
{
//   chassis_move.pid_debug.data1 = motor[0].para.state;
//   chassis_move.pid_debug.data2 = motor[1].para.state;
//   chassis_move.pid_debug.data3 = motor[2].para.state;
//   chassis_move.pid_debug.data4 = Leg_data.Spring_F[0];
//   chassis_move.pid_debug.data5 = body_data.bmi088_data->INS_angle[2];
//   chassis_move.pid_debug.data6 = Leg_data.aim_w;
    chassis_move.pid_debug.data1 = jump_flag;           // ← 监控跳跃阶段
    chassis_move.pid_debug.data2 = Leg_data.aim_set.len;  // ← 目标腿长
    chassis_move.pid_debug.data3 = Leg_data.LEG_of_L.Len; // ← 实际左腿长
    chassis_move.pid_debug.data4 = jump_force;            // ← 跳跃力
    chassis_move.pid_debug.data5 = td_l;                  // ← 左腿触地标志
    chassis_move.pid_debug.data6 = td_r;                  // ← 右腿触地标志
}

const DebugData* get_Debug(void)
{
    return &chassis_move.pid_debug;
}



static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
       
    int32_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > 4096)
    {
        relative_ecd -= 8191;
    }
    else if (relative_ecd < -4096)
    {
        relative_ecd += 8191;
    }
   
    return relative_ecd * 0.0439506775729459;
}
