#include "motor_task.h"
#include "resolve.h"
#include "user_lib.h"
#include "detect_task.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "imu_task.h"
#include "bsp_dwt.h"
#include <stdbool.h>
#include <math.h> 
#include "update.h"
#include "communicate_task.h"

uint8_t ControlMode;

static void MotorCtrlSend(void);
static void MotorEnableSend(void);
static void MotorCtrl_Clear(void); 

static void MotorCtrl_torSet(float motor1_torset,float motor2_torset,float motor3_torset,float motor4_torset);
static void MotorCtrl_velSet(float motor1_vel_set,float motor2_vel_set,float motor3_vel_set,float motor4_vel_set);
static void MotorCtrl_kdSet(float kd_set);
void up_stair(void);
void reset_all(void);
// 函数声明
void Leg_init(void);         // 腿部控制初始化
void Leg_set_mode(void);     // 腿部模式切换
void Leg_data_update(void);  // 腿部数据更新
void Leg_Calc(void);         // 腿部核心控制计算
void Leg_cmd(void);          // 腿部电机指令输出
void Leg_zero_output(void);  // 腿部电机零输出（急停/保护）
void leg_state_set(LegAllDate_t *leg_data);
void check_angle_out();
void check_angle_in();
void roll_Len_hope_calc(float *roll_Len_hope,BodyData_t* body,LegAllDate_t* leg);
void recover_motor(void);
static float bodyaccel_z_calc(const BodyData_t* body_data);
static float wheelaccel_z_calc(const BodyData_t* body_data, LEGData_t* leg_data);
static float P_calc(const LEGData_t* leg_data, vmc_leg_t* vmc, float spring_force_N);
static void F_calc(LegAllDate_t* all_data);
static void UpdateTouchdownState(LegAllDate_t* all_data);

void Touchdown_Detection_Update(LegAllDate_t* all_data);
void rosovemode();
void touchdown_cheak(void);
float get_foot_force(GasSpringConfig *cfg, float l_leg);//弹簧力计算
void gas_spring_init(GasSpringConfig *cfg);
void jump(void);
// 全局变量，腿部主数据结构体和机体状态结构体
LegAllDate_t Leg_data;
BodyData_t body_data;
vmc_leg_t vmcL;
vmc_leg_t vmcR;
bmi088_real_data_t ins;
extern motor_t motor[num]; // 全局达妙电机结构体
AdaptivePitch_t g_adaptive_ctrl;
extern chassis_move_t chassis_move;
ControlData_t balance_ctrl_L;
ControlData_t balance_ctrl_R; 
extern float LqrMatK[4][10];
float jump_flag=0;
extern uint8_t leg_mode;
extern uint8_t wheel_mode;
extern uint8_t chassis_mode;
// 辅助函数：浮点数限幅
static float ClipFloat(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}

//左右直接加
float roll_Len_hope[2]={0,0};//roll补偿
//左右都正
float gravity_forward[2]={0,0};//重力补偿前馈
//左腿减，右腿加
float lateral_inertia[2]={0,0};//侧向惯性补偿

float leg_angle_set_L_1,leg_angle_set_R_1,leg_angle_set_L_2,leg_angle_set_R_2;
float Len_L_flag=0,Len_R_flag=0;
float current_angle_L,current_angle_R;

float L_target_ecd = -1.26031835;
float R_target_ecd = -1.26529521;

float L_target_angle_1,R_target_angle_1;//期望角度1，轨迹规划阶段
float L_target_angle_2=6.20,R_target_angle_2=6.20;//期望角度2，收腿起立阶段
float recover_flag=0;

static bool rc_lost_latch = false;
int cnttt=0;
float firstflag = 1;

float recover_cnt=0;
//由于角度过大触发的强制安全锁定标志位
static bool wait_for_safety_reset = false;

// [鏂板] 鑷姩鑷捣鏍囧織浣嶄笌鏃堕棿璁板綍
bool enable_auto_recover = true; // 鏄惁寮€鍚嚜鍔ㄥ€掑湴鑷捣
uint32_t angle_out_tick = 0;

// [鏂板] 鑷姩鑷捣寤舵椂澶勭悊鍑芥暟
void handle_auto_recover_logic(void) {
    if (!enable_auto_recover) return;
    
    // 濡傛灉宸茬粡瑙﹀彂浜嗗€掑湴澶辨帶锛屽苟涓斿綋鍓嶅浜庡己鍒堕攣瀹氱瓑寰呯姸鎬�
    if (wait_for_safety_reset && Leg_data.if_angle_out_of_control) {
        // 璁℃椂瓒呰繃 200ms 鍚庤嚜鍔ㄨВ闄ら攣瀹�
        if (HAL_GetTick() - angle_out_tick >= 200) {
            wait_for_safety_reset = false; // 瑙ｉ櫎寮哄埗绛夊緟澶嶄綅閿佸畾
            recover_flag = -99;            // 閲嶇疆鎭㈠鐘舵€佹満锛屽噯澶囧紑濮嬭嚜璧�
        }
    }
}
Leg_Params_t leg_p = {
    .mass = 1.0500f,
    .l_k  = {0.263084f, -0.056887f, 0.100530f}, 
    .e_k  = {-0.367603f, 0.381107f, -0.008218f}
};
// 腿部主任务函数，RTOS任务入口
void leg_task(void const * argument)
{
  /* USER CODE BEGIN ins_task */
    osDelay(2000);
    bsp_can_init();
	
    osDelay(500);
    dm_motor_init();
    Leg_init(); // 初始化腿部控制相关参数
    BSP_USART_Init();
	  osDelay(2000);
    MotorEnableSend();
  /* Infinite loop */
  for(;;)
   {	      
        //1.数据更新与状态解算 (放在最前，方便调试)
        // 这些函数只计算不输出，提前执行可以让Keil在任何模式下都看到状态
        leg_state_set(&Leg_data);               // 处理遥控器/键盘对目标值的设定
        Leg_data_update();                      // 运动学解算、更新角度/速度等
        Touchdown_Detection_Update(&Leg_data);  // 离地检测逻辑

        // 2. 遥控器离线保护 (最高优先级)
         if(Leg_data.Leg_RC->rc_lost==1&&gimbal_data.key_err==1)
        {
            reset_all(); 
            MotorCtrl_Clear();  
            MotorCtrlSend();
            rc_lost_latch = true;
            vTaskDelay(1);
            continue; 
        }
         if(Leg_data.Leg_RC->rc_lost==0&&gimbal_data.key_err==0)
        {
            reset_all(); 
            MotorCtrl_Clear();  
            MotorCtrlSend();
            rc_lost_latch = true;
            vTaskDelay(1);
            continue; 
        }					

        //3. 安全模式判断 
        // 定义当前是否发出了“停止/安全”指令
        bool is_user_safety_cmd = false; 

        if(ControlMode == 1) //  键鼠模式 
        {
            if(chassis_mode == 0) 
            {
                is_user_safety_cmd = true;
                recover_motor(); // 允许 Ctrl+B 复位电机并重置错误
            }
        }
        else //遥控器模式 
        {
            if(Leg_data.Leg_RC->rc.s[1] == 2) // 下档位急停
            {
                is_user_safety_cmd = true;
                recover_motor();
            }
        }

        // 4. 执行安全锁逻辑 
        if(is_user_safety_cmd)
        {
            // 主动切入了安全模式
            reset_all();           // 彻底重置所有状态 
            wait_for_safety_reset = false; // 已经切入安全档，解除强制锁定
            
            MotorCtrl_Clear(); // 腿部电机力矩清零
            MotorCtrlSend();

            rc_lost_latch = true; // 防止瞬间误触缓冲
            vTaskDelay(1);
//            continue; // 跳过后续计算
        }
			handle_auto_recover_logic();
        // 5. 强制等待复位逻辑
        // (Check Angle Out 触发后的死锁)
        if(wait_for_safety_reset)
        {
            // 虽然现在模式开关可能是在"运行"位置，但之前发生过倒地
            // 必须强制机器保持无力，直到切一次安全模式
            
            // 为了安全，强制覆盖模式变量，防止 chassis_task 乱动
            if(ControlMode == 1) {
                chassis_mode = 0;
            }
            
            MotorCtrl_Clear();
            MotorCtrlSend();
            
            vTaskDelay(1);
            continue; 
        }

        // ---------------- 6. 缓冲逻辑 ----------------
        if (rc_lost_latch) {
            rc_lost_latch = false;
            MotorCtrl_Clear();
            MotorCtrlSend();
            vTaskDelay(1);
            continue;
        }

        // ---------------- 7. 倒地检测逻辑 ----------------
        // 只有当不处于 wait_for_safety_reset 且 准备运行时，才检测角度
        if(Leg_data.if_angle_out_of_control == false){
            check_angle_out(); // 如果这里检测到倒地，设置 if_angle_out_of_control=true 并置位 wait_for_safety_reset
        }

        // 如果 check_angle_out 刚刚触发了 wait_for_safety_reset，这帧直接停
        if(wait_for_safety_reset) {
             MotorCtrl_Clear();
             MotorCtrlSend();
             vTaskDelay(1);
             continue;
        }

        // ---------------- 8. 正常运行/恢复逻辑 ----------------

        // 如果处于失控恢复状态（但已经解锁了 wait_for_safety_reset），说明正在进行恢复(起立)
        if(Leg_data.if_angle_out_of_control){
            rosovemode();
        }
        else{
            // 正常平衡运控

            jump();
            touchdown_cheak();
						up_stair();
            Leg_Calc();
            Leg_cmd();
        
        }
        
  }
  /* USER CODE END ins_task */
}

void Leg_init()
{
    static float PIDPicha[3] = {2.00, 0, 0.5};//1.75
    static float PID_Len_Distance_L[3]={1.1,0.0002,10};
    static float PID_Len_Distance_R[3]={1.1,0.0002,10};
	  //收腿pid
	  static float PID_Len_resolve_L[3]={0.01,0,0};
    static float PID_Len_resolve_R[3]={0.01,0,0};//0.15
	
    static float PID_position_control_angle[3] = {0.1,0.0,0.01f};
    static float PID_position_control_speed[3] = {0.01f,0.0f,0.05f};
    
    static float  Roll_PID_Param[3] = {0.0f, 0.013f, 5.0f};
    static float recover_pid_params[3] = {0.015f, 0.0f, 0.08f}; 

    Leg_data.LEG_of_L.motor_1=get_motor_state(0);
    Leg_data.LEG_of_L.motor_2=get_motor_state(1);
    Leg_data.LEG_of_R.motor_1=get_motor_state(2);
    Leg_data.LEG_of_R.motor_2=get_motor_state(3);
    
    Leg_data.LEG_of_L.LofBig=21.5;
    Leg_data.LEG_of_L.LofSmall=25.8;
    Leg_data.LEG_of_L.LofP=0.0;
  	Leg_data.LEG_of_L.last_VofLen=0;
    Leg_data.LEG_of_R.LofBig=21.5;
    Leg_data.LEG_of_R.LofSmall=25.8;
    Leg_data.LEG_of_R.LofP=0.0;
	  Leg_data.LEG_of_R.last_VofLen=0;

    body_data.bmi088_data=get_imu_data_point();
    Leg_data.Leg_RC=get_remote_control_point();

    PID_init(&Leg_data.LegRollStabilizePid, PID_POSITION, DATA_NORMAL, Roll_PID_Param, 20.0f, 15.0);

    PID_init(&Leg_data.LegPichaPid,PID_POSITION,DATA_NORMAL,PIDPicha,10,0);
    PID_init(&Leg_data.Leg_Len_distance_Pid_L,PID_POSITION,DATA_NORMAL,PID_Len_Distance_L,2,0.8);
    PID_init(&Leg_data.Leg_Len_distance_Pid_R,PID_POSITION,DATA_NORMAL,PID_Len_Distance_R,2,0.8);
		PID_init(&Leg_data.Leg_Len_resolve_Pid_L,PID_POSITION,DATA_NORMAL,PID_Len_resolve_L,0.2,0);//1.5
    PID_init(&Leg_data.Leg_Len_resolve_Pid_R,PID_POSITION,DATA_NORMAL,PID_Len_resolve_R,0.2,0);
	
	  PID_init(&Leg_data.recover_pitch_pid, PID_POSITION, DATA_NORMAL, recover_pid_params, 0.4, 0.0f); // max_out=1.0, max_iout=0
		
    Leg_data.aimlenL=20;
    Leg_data.aimlenR=20;
    Leg_data.LenKp_R=0.1;
    Leg_data.LenKp_L=0.5;
    Leg_data.LenKd=0;
    
    Leg_data.aim_set.len=20;
	  Leg_data.if_angle_out_of_control = true;
//    Leg_data.if_angle_out_of_control = false;
    recover_flag=-99;
    VMC_init(&vmcL);
    VMC_init(&vmcR);

	  gas_spring_init(&Leg_data.spring_l);
	  gas_spring_init(&Leg_data.spring_r);
    // 初始化离地检测状态
    Leg_data.touchdown_status.state = TD_STATE_GROUNDED;
     Leg_data.touchdown_status.left_state = TD_STATE_GROUNDED;
    Leg_data.touchdown_status.right_state = TD_STATE_GROUNDED;
    
    Leg_data.touchdown_status.debounce_counter = 0;
    Leg_data.touchdown_status.left_wheel_support_force = 0;
    Leg_data.touchdown_status.right_wheel_support_force = 0;
    Leg_data.touchdown_status.state_change_time = 0;
}

void check_angle_in(){
    if(recover_flag==3){
		Leg_data.if_angle_out_of_control = false;
		
	}     //检测到标志位之后，开启lqr模式}
}

void check_angle_out(){
	if(Leg_data.Leg_RC->rc.s[1]==1)
		return;
		
    if(
        fabs(body_data.bodyTiltAngle) > 1.0
    ||
        fabs(body_data.uprightRodAngle_L) > 1.0
    ||
        fabs(body_data.uprightRodAngle_R) > 1.0
		||  
				fabs(Leg_data.LEG_of_L.Angle)>0.8
		||
				fabs(Leg_data.LEG_of_R.Angle)>0.8
		
      )
    {
        // [鏂板] 璁板綍鍒氬垰鍙戠敓鍊掑湴鏃剁殑鏃堕棿鎴�
        if (Leg_data.if_angle_out_of_control == false) {
            angle_out_tick = HAL_GetTick();
        }

        // 瑙﹀彂澶辨帶
        Leg_data.if_angle_out_of_control = true;
        // 瑙﹀彂杩欎釜鏍囧織浣嶏紝鎰忓懗鐫€蹇呴』鍏堝垏鍒板畨鍏ㄦā寮忔竻闄ゆ鏍囧織锛屾墠鑳借繘琛屽悗缁搷浣�
        wait_for_safety_reset = true; 
        
        // 寮哄埗杩欎竴甯у氨鍋滄杈撳嚭
        MotorCtrl_Clear();
    }
}

void leg_angle_update_R(vmc_leg_t *vmcr,LEGData_t *leg){
        if(leg->motor_2->para.pos>0){
            vmcr->phi4 = (leg->motor_2->para.pos-R_Big_zero) * twelve2PI;
        }
        else if(leg->motor_2->para.pos<=0){
            vmcr->phi4 = (leg->motor_2->para.pos - R_Big_zero) * twelve2PI;
            if(vmcr->phi4<-PI)vmcr->phi4+=2*PI;
            if(vmcr->phi4>PI)vmcr->phi4-=2*PI;
        }

        if(leg->motor_1->para.pos>0){
            vmcr->phi1 = -(leg->motor_1->para.pos-R_Small_zero) * twelve2PI;
        }
        else if(leg->motor_1->para.pos<=0){
            vmcr->phi1 = -(leg->motor_1->para.pos - R_Small_zero) * twelve2PI;
            if(vmcr->phi1<-PI)vmcr->phi1+=2*PI;
            if(vmcr->phi1>PI)vmcr->phi1-=2*PI;
        }	  
        vmcr->phi1 = PI - vmcr->phi1;
}

void leg_angle_update_L(vmc_leg_t *vmcl,LEGData_t *leg){
        if(leg->motor_2->para.pos>0){
            vmcl->phi4 = -(leg->motor_2->para.pos-L_Big_zero) * twelve2PI;
        }
        else if(leg->motor_2->para.pos<=0){
            vmcl->phi4 = -(leg->motor_2->para.pos - L_Big_zero) * twelve2PI;
            if(vmcl->phi4<-PI)vmcl->phi4+=2*PI;
            if(vmcl->phi4>PI)vmcl->phi4-=2*PI;
        }

        if(leg->motor_1->para.pos>0){
            vmcl->phi1 = (leg->motor_1->para.pos-L_Small_zero) * twelve2PI;
        }
        else if(leg->motor_1->para.pos<=0){
            vmcl->phi1 = (leg->motor_1->para.pos - L_Small_zero) * twelve2PI;
            if(vmcl->phi1<-PI)vmcl->phi1+=2*PI;
            if(vmcl->phi1>PI)vmcl->phi1-=2*PI;
        }  
        vmcl->phi1 = PI - vmcl->phi1;
}

float g,h;
float adaptive_pitch_offset;


// 腿部数据更新，主要进行正运动学解算和机体状态计算
void Leg_data_update()
{
    leg_angle_update_R(&vmcR,&Leg_data.LEG_of_R);
    leg_angle_update_L(&vmcL,&Leg_data.LEG_of_L);
                                     
    static fp32 controller_dt_ = 0;
    static uint32_t last_time = 0;
    
    // [修复] 增加对 dt 的保护，防止除以零产生的 Inf/NaN 传给 VMC
    fp32 dt_raw = DWT_GetDeltaT(&last_time);
    if (dt_raw < 0.0001f) {
        controller_dt_ = 0.0001f; // 给予一个极小值避免除以0，或者选择直接return
    } else {
        controller_dt_ = dt_raw;
    }

    if(Leg_data.if_angle_out_of_control == false)
        if(controller_dt_ > 0.1) return; // 这里的return会导致 dt 正常但后续逻辑跳过，初次运行容易发生

    // [建议] 确保 VMC 计算时 dt 有效
    VMC_calc_1_left(&vmcL, body_data.bmi088_data, controller_dt_);
    VMC_calc_1_right(&vmcR, body_data.bmi088_data, controller_dt_);
    
    ForwardKinematicsSolution_L(&Leg_data.LEG_of_L); // 左腿正运动学
    ForwardKinematicsSolution_R(&Leg_data.LEG_of_R); // 右腿正运动学

	//变腿长k
    float avg_len = (Leg_data.LEG_of_L.Len + Leg_data.LEG_of_R.Len) / 2.0f;
    K_Lookup_Simple(avg_len, LqrMatK);  // 直接更新全局LqrMatK
		
		
		
    // 计算竖直杆角度 = 左右腿角度差的一半 + 机体倾角
//    body_data.uprightRodAngle = (-Leg_data.LEG_of_L.Angle+Leg_data.LEG_of_R.Angle)*0.5f+body_data.bodyTiltAngle;
    //body_data.rodRelativeToBodyAngle = Leg_data.LEG_of_L.Angle;// 备用：杆相对机体角度
    
    body_data.uprightRodAngle_L = -Leg_data.LEG_of_L.Angle+body_data.bodyTiltAngle;
    body_data.uprightRodAngle_R = -Leg_data.LEG_of_R.Angle+body_data.bodyTiltAngle;
	body_data.average_LegAngle =(Leg_data.LEG_of_R.Angle+Leg_data.LEG_of_L.Angle)/2;
//	body_data.uprightRodAngle_L = -Leg_data.LEG_of_L.Angle;
//    body_data.uprightRodAngle_R = -Leg_data.LEG_of_R.Angle;
	body_data.average_LegLen = (Leg_data.LEG_of_R.Len+Leg_data.LEG_of_L.Len)/2;
	
    body_data.uprightRodAngle = (body_data.uprightRodAngle_R+body_data.uprightRodAngle_L)/2;

    // 计算竖直杆角速度 = 左右腿角速度差的一半 + 机体角速度
//    body_data.uprightRodAngularSpeed = (-Leg_data.LEG_of_L.WofAngle + Leg_data.LEG_of_R.WofAngle)*0.5f+ body_data.bodyTiltAngularSpeed;
    body_data.uprightRodAngularSpeed_L = -Leg_data.LEG_of_L.WofAngle + body_data.bodyTiltAngularSpeed;
    body_data.uprightRodAngularSpeed_R = -Leg_data.LEG_of_R.WofAngle + body_data.bodyTiltAngularSpeed;
    body_data.uprightRodAngularSpeed = (body_data.uprightRodAngularSpeed_R + body_data.uprightRodAngularSpeed_L)/2;
	
//	Leg_data.Spring_F[0]=get_foot_force(&Leg_data.spring_l,Leg_data.LEG_of_L.Len/100);
//	Leg_data.Spring_F[1]=get_foot_force(&Leg_data.spring_r,Leg_data.LEG_of_R.Len/100);

    // //腿长差，目标腿长减当前腿长
     Leg_data.Len_gap[0] = Leg_data.aim_set.len-Leg_data.LEG_of_L.Len;
     Leg_data.Len_gap[1] = Leg_data.aim_set.len-Leg_data.LEG_of_R.Len;

    // /*特殊补偿，用当前腿长减去腿长差值，由于气弹簧的力随腿长变短而变小
    // 比如我当前腿长20我期望腿长15，则腿长差值为-5
    // 那我补偿的时候反向减去则气弹簧的腿长计算用的是20-（-5）=25
    // 由于气弹簧补偿力在我可调腿长的范围内是随腿长的增加而减少的，所以此时气弹簧的补偿其实是更大的，于是腿长是收敛更快的

    // 又比如我落地的时候，我目标腿长20，实际腿长15，腿长差值就为5，于是补偿时就按10补偿
    // 因此对气弹簧的补偿偏小，所以气弹簧本身的力会出力，让腿长回到20
    // */
	 Leg_data.Spring_F[0]=get_foot_force(&Leg_data.spring_l,(Leg_data.LEG_of_L.Len-Leg_data.Len_gap[0])/100);
	 Leg_data.Spring_F[1]=get_foot_force(&Leg_data.spring_r,(Leg_data.LEG_of_R.Len-Leg_data.Len_gap[1])/100);
		
}

// 以下为中间变量，便于调试和数据传递
float FxSetOfL;
float FySetOfL;
float FxSetOfR;
float FySetOfR;
float picha;
float F_len_L;
float F_len_R;
//上台阶
float up_stair_k=1,up_stair_flag=0,up_wheel=1;
void up_stair(void){
	//当左拨杆不为1的时候
	return;
	if(Leg_data.Leg_RC->rc.s[1]!=1){
	up_stair_flag=3;
	return;
	}
	
	if(Leg_data.Leg_RC->rc.s[1]==1&&up_stair_flag==3){
		up_stair_flag=0;
		
	}	
	if(up_stair_flag==0){
		up_stair_k=0.3;
		up_stair_flag=1;
	}
	
	if(up_stair_flag==1&& body_data.average_LegAngle<-0.8){
			Leg_data.aim_set.len=18;
			up_stair_flag=2;	
		
	}		
	
	if(up_stair_flag==2&&body_data.average_LegLen<20){
		up_stair_k=1;
		up_stair_flag=3;
	}
	
}

float jump_cnt=0,jump_force=0;
void jump(void){
	//遥控器检测是否跳跃指令
	return;
	if(Leg_data.Leg_RC->rc.ch[4]>500){
		jump_cnt++;
		if(jump_cnt>500)										 jump_flag=1;
	}
	else if(jump_flag==0&&Leg_data.Leg_RC->rc.ch[4]<500){		 
		jump_cnt=0;
        if(jump_flag == 0) jump_cnt=0;
    }

    if(jump_flag == 0)     jump_force = 0;
	
//	if(jump_flag==1){//先收腿蓄势
//		if(Leg_data.aim_set.len>16)		Leg_data.aim_set.len-=0.03;
//		if(Leg_data.LEG_of_L.Len<16&&Leg_data.LEG_of_R.Len<16)  jump_flag=2;
//	}
		
	//起跳
	if(jump_flag==1){
		jump_force=-3.0;
//		if(Leg_data.aim_set.len<40)  	Leg_data.aim_set.len+=0.2;
		
		if(Leg_data.LEG_of_L.Len>40&&Leg_data.LEG_of_R.Len>40)	 jump_flag=3;
	}
	
	//起跳后达到目标腿长，后收腿
	if(jump_flag==3){
		
		jump_force=0.5;
		if(Leg_data.aim_set.len>20) 
		Leg_data.aim_set.len-=0.20;
		if (Leg_data.LEG_of_L.Len<20&&Leg_data.LEG_of_R.Len<20)	 jump_flag=4;
	}
        
    if(jump_flag==4){
        jump_force = 0;
    }
}

float td_l=1,td_l_k=1,td_r=1,td_r_k=1,td=1,jp_td_cnt=0;
void touchdown_cheak(void){
//	if(Leg_data.touchdown_status.state==TD_STATE_AIRBORNE&&chassis_move.chassis_RC->rc.s[0]==1)
//	if(Leg_data.Leg_RC->rc.ch[4]<600)
//		return;
	
//	if(jump_flag==1 || jump_flag==3){
//        td_l = 0;
//        td_r = 0;
//        return; // ← 直接返回，不执行后续的离地检测逻辑
//    }
//if (gimbal_data.rc_data.rc_sr!=1) 
  return;
	if(Leg_data.touchdown_status.left_state==TD_STATE_AIRBORNE){ td_l=0;td_l_k=1;}
	else { td_l=1.0;td_l_k=1;}
	if(Leg_data.touchdown_status.right_state==TD_STATE_AIRBORNE) {td_r=0;td_r_k=1;}
	else 		{td_r=1.0;td_r_k=1;}
	if(Leg_data.touchdown_status.state==TD_STATE_GROUNDED&&jump_flag==4){
            jump_flag = 0;
    }
	if(Leg_data.touchdown_status.state==TD_STATE_GROUNDED)	td=0;
	else 													td=1;
}
float target_vel_raw;
void leg_state_set(LegAllDate_t *leg_data)
{

//按键控制
 if(ControlMode == 1)
 {
	 //腿长控制
	 if(gimbal_data.rc_data.rc_key_v==64)//Q升腿
	 leg_data->aim_set.len +=0.07;
	 if(gimbal_data.rc_data.rc_key_v==128)//E降腿
	 leg_data->aim_set.len -=0.07;
	 
	 if(leg_data->aim_set.len>38) leg_data->aim_set.len=38;
	 if(leg_data->aim_set.len<17) leg_data->aim_set.len=17;
	 

	 if(gimbal_data.rc_data.rc_key_v==1)//W前
	 target_vel_raw  = 2.0;	 
	 if(gimbal_data.rc_data.rc_key_v==2)//S后
	 target_vel_raw  =-1.5;
	 if(gimbal_data.rc_data.rc_key_v!=1&&gimbal_data.rc_data.rc_key_v!=2)
	 target_vel_raw  = 0;
	 
   const float vel_ramp_step = 0.00400f; // 加减速斜率0.003
	 
	   //加减速斜坡
  if (target_vel_raw > leg_data->aim_vel) {
      leg_data->aim_vel += vel_ramp_step;
      if (leg_data->aim_vel > target_vel_raw) 
      leg_data->aim_vel = target_vel_raw;
    } 
    else if (target_vel_raw < leg_data->aim_vel) {
        leg_data->aim_vel -= vel_ramp_step;
        if (leg_data->aim_vel < target_vel_raw) 
            leg_data->aim_vel = target_vel_raw;
    }

    //死区处理 (摇杆回中时快速刹车)
    const float vel_deadzone = 0.1f;
    if (fabs(target_vel_raw) < 0.1f) {
        if (fabs(leg_data->aim_vel) < vel_deadzone) {
            leg_data->aim_vel = 0.0f; 
        } else {//刹车速度为加速速度的一个倍速
            leg_data->aim_vel -= (leg_data->aim_vel / fabs(leg_data->aim_vel)) * vel_ramp_step * 0.1f;
        }
    }

    // 速度限幅
    leg_data->aim_vel = ClipFloat(leg_data->aim_vel, -2.0f, 2.0f);//4，4

    //动起来的时候目标与实际相等，不控，停下来的时候控
    if (fabs(leg_data->aim_vel) > 0.1f || fabs(body_data.kalman_vel) > 0.4f
			){
        leg_data->aim_dist = body_data.kalman_dist; // 实时跟随
    }
    else {
       
    }
		float target_w_raw;
		if(gimbal_data.rc_data.rc_key_v==4)
    //角速度控制 逻辑同线速度
    target_w_raw =15;
		

		if(gimbal_data.rc_data.rc_key_v==8)
    //角速度控制 逻辑同线速度
    target_w_raw =6;
		
    if(gimbal_data.rc_data.rc_key_v!=4&&gimbal_data.rc_data.rc_key_v!=8) 
		target_w_raw =0;
		
    const float w_ramp_step = 0.02f;
    
    //  加减速斜坡
    if (target_w_raw > leg_data->aim_w) {
        leg_data->aim_w += w_ramp_step;
        if (leg_data->aim_w > target_w_raw) 
            leg_data->aim_w = target_w_raw;
    } 
    else if (target_w_raw < leg_data->aim_w) {
        leg_data->aim_w -= w_ramp_step;
        if (leg_data->aim_w < target_w_raw) 
            leg_data->aim_w = target_w_raw;
    }

    // 死区刹车
    const float w_deadzone = 0.9f;
    if (fabs(target_w_raw) < 0.9f) {
        if (fabs(leg_data->aim_w) < w_deadzone)     {leg_data->aim_w = 0.0f;}
        else     {leg_data->aim_w -= (leg_data->aim_w / fabs(leg_data->aim_w)) * w_ramp_step * 1.0f;}
    }
    // 限幅
    const float max_w = 10.0;
    if (fabs(leg_data->aim_w) > max_w) {
        leg_data->aim_w = (leg_data->aim_w / fabs(leg_data->aim_w)) * max_w;}

    //角度锁定逻辑
    if (fabs(leg_data->aim_w) > 0.5f) {//0.9
        leg_data->aim_angle = body_data.bmi088_data->INS_angle[0] * Angle2Radian;
    } 
    else {
			leg_data->aim_angle =(chassis_move.yaw_angle+body_data.bmi088_data->INS_angle[0])* Angle2Radian;
    }//(chassis_move.yaw_angle+body_data.bmi088_data->INS_angle[0])* Angle2Radian
		
 }
//遥控器控制
 else
 {
	 //腿长控制
  leg_data->aim_set.len +=(int)(Leg_data.Leg_RC->rc.ch[4]/330.0)*0.02; //660/8 cm
	
	if(leg_data->aim_set.len>40) leg_data->aim_set.len=40;
	if(leg_data->aim_set.len<12) leg_data->aim_set.len=12;
	
  //线速度控制
  float target_vel_raw = Leg_data.Leg_RC->rc.ch[3]/280.0f;//280 
  const float vel_ramp_step = 0.003f; // 加减速斜率
    
  //加减速斜坡
  if (target_vel_raw > leg_data->aim_vel) {
      leg_data->aim_vel += vel_ramp_step;
      if (leg_data->aim_vel > target_vel_raw) 
      leg_data->aim_vel = target_vel_raw;
    } 
    else if (target_vel_raw < leg_data->aim_vel) {
        leg_data->aim_vel -= vel_ramp_step;
        if (leg_data->aim_vel < target_vel_raw) 
            leg_data->aim_vel = target_vel_raw;
    }

    //死区处理 (摇杆回中时快速刹车)
    const float vel_deadzone = 0.1f;
    if (fabs(target_vel_raw) < 0.1f) {
        if (fabs(leg_data->aim_vel) < vel_deadzone) {
            leg_data->aim_vel = 0.0f; 
        } else {//刹车速度为加速速度的一个倍速
            leg_data->aim_vel -= (leg_data->aim_vel / fabs(leg_data->aim_vel)) * vel_ramp_step * 0.1f;
        }
    }

    // 速度限幅
    leg_data->aim_vel = ClipFloat(leg_data->aim_vel, -2.0f, 2.0f);//4，4

    //动起来的时候目标与实际相等，不控，停下来的时候控
    if (fabs(leg_data->aim_vel) > 0.1f || fabs(body_data.kalman_vel) > 0.7f
			){
        leg_data->aim_dist = body_data.kalman_dist; // 实时跟随
    }
    else {
       
    }
		
		float target_w_raw;
		if(Leg_data.Leg_RC->rc.ch[2]>600)
    //角速度控制 逻辑同线速度
    target_w_raw =-6;//(gimbal_data.rc_data.vx_set-15) / 180.0f; //110//55//-8;
     else if (Leg_data.Leg_RC->rc.ch[2]<-600)
		target_w_raw =6;
    const float w_ramp_step = 0.018f;
    
    //  加减速斜坡
    if (target_w_raw > leg_data->aim_w) {
        leg_data->aim_w += w_ramp_step;
        if (leg_data->aim_w > target_w_raw) 
            leg_data->aim_w = target_w_raw;
    } 
    else if (target_w_raw < leg_data->aim_w) {
        leg_data->aim_w -= w_ramp_step;
        if (leg_data->aim_w < target_w_raw) 
            leg_data->aim_w = target_w_raw;
    }

    // 死区刹车
    const float w_deadzone = 0.9f;
    if (fabs(target_w_raw) < 0.9f) {
        if (fabs(leg_data->aim_w) < w_deadzone)     {leg_data->aim_w = 0.0f;}
        else     {leg_data->aim_w -= (leg_data->aim_w / fabs(leg_data->aim_w)) * w_ramp_step * 1.0f;}
    }
    // 限幅
    const float max_w = 10.0;
    if (fabs(leg_data->aim_w) > max_w) {
        leg_data->aim_w = (leg_data->aim_w / fabs(leg_data->aim_w)) * max_w;}

    //角度锁定逻辑
    if (fabs(leg_data->aim_w) > 0.5f) {//0.9
        leg_data->aim_angle = body_data.bmi088_data->INS_angle[0] * Angle2Radian;
    } 
    else {
			leg_data->aim_angle =(chassis_move.yaw_angle+body_data.bmi088_data->INS_angle[0])* Angle2Radian;
    }//(chassis_move.yaw_angle+body_data.bmi088_data->INS_angle[0])* Angle2Radian

  }
}
 
    



float LqrMatK[4][10] =
{	//这个参数加减速的时候短腿长前后会触地
//    -16.503,  -16.967,  -9.8747,  -1.6233,  -31.465,  -3.1324,  -5.7368,  -2.0919,  -27.917,  -4.409,
//    -16.503,  -16.967,  9.8747,  1.6233,  -5.7368,  -2.0919,  -31.465,  -3.1324,  -27.917,  -4.409,
//    7.0001,  6.0399,  -46.07,  -8.4783,  70.826,  3.7472,  0.68957,  0.76512,  -58.336,  -5.2367,
//    7.0001,  6.0399,  46.07,  8.4783,  0.68957,  0.76512,  70.826,  3.7472,  -58.336,  -5.2367
//	
	//正常20cm腿长
//    -10.572,  -8.9085,  -6.1679,  -0.63168,  -17.078,  -2.0561,  -3.9275,  -1.0091,  -27.38,  -3.1869,
//    -10.572,  -8.9085,  6.1679,  0.63168,  -3.9275,  -1.0091,  -17.078,  -2.0561,  -27.38,  -3.1869,
//    7.2312,  6.0885,  -38.425,  -7.8972,  27.054,  2.2053,  -4.0062,  0.2767,  -100.96,  -7.4112,
//    7.2312,  6.0885,  38.425,  7.8972,  -4.0062,  0.2767,  27.054,  2.2053,  -100.96,  -7.4112
	
//    -11.717,  -14.003,  -10.043,  -2.0762,  -30.149,  -2.5088,  -4.6045,  -1.8142,  -25.159,  -4.3586,
//    -11.717,  -14.003,  10.043,  2.0762,  -4.6045,  -1.8142,  -30.149,  -2.5088,  -25.159,  -4.3586,
//    3.7903,  2.97,  -45.742,  -10.314,  69.003,  2.7045,  -1.9771,  0.38585,  -55.967,  -7.6798,
//    3.7903,  2.97,  45.742,  10.314,  -1.9771,  0.38585,  69.003,  2.7045,  -55.967,  -7.6798
	
//    -15.568,  -16.537,  -10.875,  -3.5964,  -31.227,  -2.9963,  -6.1031,  -2.0597,  -29.704,  -4.4602,
//    -15.568,  -16.537,  10.875,  3.5964,  -6.1031,  -2.0597,  -31.227,  -2.9963,  -29.704,  -4.4602,
//    8.7408,  8.1893,  -42.63,  -14.764,  82.226,  4.2254,  -2.3749,  0.83304,  -68.825,  -5.6479,
//    8.7408,  8.1893,  42.63,  14.764,  -2.3749,  0.83304,  82.226,  4.2254,  -68.825,  -5.6479
//	
    -14.667,  -14.633,  -7.896,  -1.5388,  -27.012,  -4.5805,  -8.3854,  -1.6494,  -31.236,  -4.3349,
    -14.667,  -14.633,  7.896,  1.5388,  -8.3854,  -1.6494,  -27.012,  -4.5805,  -31.236,  -4.3349,
    5.6498,  6.0151,  -34.92,  -8.6732,  35.444,  4.2979,  -4.0152,  0.30177,  -95.194,  -8.3127,
    5.6498,  6.0151,  34.92,  8.6732,  -4.0152,  0.30177,  35.444,  4.2979,  -95.194,  -8.3127
	
	//还可以
//    -15.703,  -18.055,  -9.9563,  -2.0981,  -32.111,  -3.1339,  -5.6968,  -2.4463,  -27.049,  -4.6961,
//    -15.703,  -18.055,  9.9563,  2.0981,  -5.6968,  -2.4463,  -32.111,  -3.1339,  -27.049,  -4.6961,
//    5.8362,  5.0258,  -44.819,  -10.154,  83.661,  3.6973,  4.4754,  1.2405,  -38.366,  -4.3357,
//    5.8362,  5.0258,  44.819,  10.154,  4.4754,  1.2405,  83.661,  3.6973,  -38.366,  -4.3357

};


extern float angle_set;
float a;
float LEG_gravity_R;
float LEG_gravity_L;
float L_big_angle;
float L_small_angle;
float R_big_angle;
float R_small_angle;
float n;
extern float sp,sp_k;
extern float vel_integrator;

const float MatKLeg_L   = 0.02f;//-0.08f; 
const float MatKLeg_R   = 0.02f;//-0.08f;  -1.2  
const float F_up_out = -1.45f;  //-1.15
// 腿部核心控制计算
extern float yaw_error;
float vel_error=0,dist_error=0;
void Leg_Calc()
{	
    // pitch角度PID补偿
    picha =PID_calc(&Leg_data.LegPichaPid, (Leg_data.LEG_of_L.Angle - Leg_data.LEG_of_R.Angle), 0);
    // picha=0;
   
//    if(gimbal_data.rc_data.rc_sl!=2)
//		{
        F_len_R=PID_calc(&Leg_data.Leg_Len_distance_Pid_R,Leg_data.LEG_of_R.Len,Leg_data.aim_set.len);//无roll
        F_len_L=PID_calc(&Leg_data.Leg_Len_distance_Pid_L,Leg_data.LEG_of_L.Len,Leg_data.aim_set.len);
//    }
//    else
//		{
//		    roll_Len_hope_calc(roll_Len_hope,&body_data,&Leg_data);
//        F_len_R=PID_calc(&Leg_data.Leg_Len_distance_Pid_R,Leg_data.LEG_of_R.Len,roll_Len_hope[1]);
//        F_len_L=PID_calc(&Leg_data.Leg_Len_distance_Pid_L,Leg_data.LEG_of_L.Len,roll_Len_hope[0]);
//    }
		L_big_angle = (vmcL.phi2 - HalfOfPi);
		R_big_angle = (vmcR.phi2 - HalfOfPi);
		L_small_angle = (vmcL.phi3 - HalfOfPi);
		R_small_angle = (vmcR.phi3 - HalfOfPi);
	
		vel_error=Leg_data.aim_vel - body_data.kalman_vel;	
	dist_error=Leg_data.aim_dist - body_data.kalman_dist;
	
  vel_error=ClipFloat(vel_error,-0.3,0.3);
	dist_error=ClipFloat(dist_error,-0.3,0.3);
	
    vmcR.Tp = 
	(
	(0.0 - body_data.bodyTiltAngle)  * LqrMatK[3][8] *td_r
	+ (0 - body_data.bodyTiltAngularSpeed)  * LqrMatK[3][9]*td_r
	+ (vel_error) * LqrMatK[3][1]*sp*td_r
	+ (dist_error) * LqrMatK[3][0]*sp*td_r
//	+ (yaw_error) *LqrMatK[3][2]*td_r
	+ (Leg_data.aim_w - body_data.bmi088_data->gyro[2]) * LqrMatK[3][3]*td_r*sp
	+ (0 - body_data.uprightRodAngle_R)  * LqrMatK[3][6]*td_l_k
	+ (0 - body_data.uprightRodAngularSpeed_R) * LqrMatK[3][7]*td_l_k
	+ (0  - body_data.uprightRodAngle_L)  * LqrMatK[3][4] *td_r
    + (0 - body_data.uprightRodAngularSpeed_L) * LqrMatK[3][5] *td_r
	)
	* MatKLeg_R*sp_k+picha*1.5;//-LEG_gravity_R*0.021;
//	vmcR.Tp =-LEG_gravity_R*0.021;
//	vmcR.Tp =picha*1.5;
//	vmcR.Tp =0;
//	vmcR.F0 = -F_len_R*1.3+F_up_out+Leg_data.Spring_F[1]*0.036;
	vmcR.F0 = -F_len_R*1.3+F_up_out*cosf(body_data.uprightRodAngle_R)+jump_force+Leg_data.Spring_F[1]*0.03;
//	vmcR.F0 = Leg_data.Spring_F[1]*0.026;
//	vmcR.F0 =0;
//	vmcR.F0 = F_up_out;
	vmcL.Tp = 
	(
	(0  - body_data.bodyTiltAngle)  * LqrMatK[2][8]*td_l
	+ (0 - body_data.bodyTiltAngularSpeed)  * LqrMatK[2][9]*td_l
	+ (vel_error) * LqrMatK[2][1]*sp*td_l
	+ (dist_error) * LqrMatK[2][0]*sp*td_l
//	+ (yaw_error) *LqrMatK[2][2]*td_l*sp
	+ (Leg_data.aim_w - body_data.bmi088_data->gyro[2]) * LqrMatK[2][3]*td_l*sp
	+ (0  - body_data.uprightRodAngle_L)  * LqrMatK[2][4]*td_r_k
	+ (0 - body_data.uprightRodAngularSpeed_L) * LqrMatK[2][5]*td_r_k
	+ (0 - body_data.uprightRodAngle_R)  * LqrMatK[2][6] *td_l
    + (0 - body_data.uprightRodAngularSpeed_R) * LqrMatK[2][7] *td_l
	)
	* MatKLeg_L*sp_k-picha*1.5;//-LEG_gravity_L*0.018;
//	vmcL.Tp = -LEG_gravity_L*0.018;
//	vmcL.Tp =-picha*1.5;
////	vmcL.Tp = 0;
	// 通过雅可比矩阵将力转换为电机指令
//	vmcL.F0 = -F_len_L*1.3+F_up_out+Leg_data.Spring_F[0]*0.035;
	vmcL.F0 = -F_len_L*1.3+F_up_out*cosf(body_data.uprightRodAngle_L)+jump_force+Leg_data.Spring_F[0]*0.03;
//  vmcL.F0 = -F_len_L*1.1;//+Leg_data.Spring_F[0]*0.035;
//	vmcL.F0 = Leg_data.Spring_F[0]*0.26;
//	vmcL.F0 =0;
	
	if(ControlMode == 1)//KEY
	{	
		if(chassis_mode==0)
		{
		  vmcR.F0 =0;
			vmcR.Tp =0;
			vmcL.F0 =0;
			vmcL.Tp =0;
			Leg_data.if_angle_out_of_control = true;
			recover_flag=-99;		
		}
  }
	else
	{
		if (Leg_data.Leg_RC->rc.s[1]==2)
		{
			vmcR.F0 =0;
			vmcR.Tp =0;
			vmcL.F0 =0;
			vmcL.Tp =0;
			Leg_data.if_angle_out_of_control = true;
			recover_flag=-99;		
		}
	}
//	ClipFloat(vmcR.Tp,-1.5,-1.5);
//	ClipFloat(vmcL.Tp,-1.5,-1.5);
  Jacobian(FxSetOfL, FySetOfL, &Leg_data.LEG_of_L);
  Jacobian(FxSetOfR, FySetOfR, &Leg_data.LEG_of_R);
 
  	VMC_calc_2(&vmcR);
    VMC_calc_2(&vmcL);
}


/**
 * @brief 发送电机使能
 * @param  void
 */
static void MotorEnableSend(void) {
	osDelay(3);
	dm_motor_enable(&hfdcan1, &motor[Moter_leg_L_f]);
	osDelay(3);
	dm_motor_enable(&hfdcan1, &motor[Moter_leg_L_b]);
	osDelay(3);
	dm_motor_enable(&hfdcan1, &motor[Moter_leg_R_f]);
	osDelay(3);
	dm_motor_enable(&hfdcan1, &motor[Moter_leg_R_b]);
	osDelay(3);   
}
static void MotorCtrl_Clear(void){
    for(int i = 0; i < 4; i++){
        motor[i].ctrl.kd_set  = 0.0f;
        motor[i].ctrl.kp_set  = 0.0f;
        motor[i].ctrl.vel_set = 0.0f;
        motor[i].ctrl.pos_set = 0.0f;
        motor[i].ctrl.tor_set = 0.0f;
    }
}
static void MotorCtrlSend(void){
    vTaskDelay(1);
    dm_motor_ctrl_send(&hfdcan1, &motor[0]);
    dm_motor_ctrl_send(&hfdcan1, &motor[1]);
    vTaskDelay(1);
    dm_motor_ctrl_send(&hfdcan1, &motor[2]);
    dm_motor_ctrl_send(&hfdcan1, &motor[3]);

}
static void MotorCtrl_torSet(float motor1_torset,float motor2_torset,float motor3_torset,float motor4_torset){
    motor[0].ctrl.tor_set = motor1_torset;
    motor[1].ctrl.tor_set = motor2_torset;
    motor[2].ctrl.tor_set = motor3_torset;
    motor[3].ctrl.tor_set = motor4_torset;
}
static void MotorCtrl_velSet(float motor1_vel_set,float motor2_vel_set,float motor3_vel_set,float motor4_vel_set){
    motor[0].ctrl.vel_set = motor1_vel_set;
    motor[1].ctrl.vel_set = motor2_vel_set;
    motor[2].ctrl.vel_set = motor3_vel_set;
    motor[3].ctrl.vel_set = motor4_vel_set;
}
static void MotorCtrl_kdSet(float kd_set){
    for(int i = 0; i < 4; i++) {
        motor[i].ctrl.kd_set = kd_set;
    }
}
// 腿部电机指令输出
void Leg_cmd()
{
		abs_limit(&vmcL.torque_set[0], 15.0);
    abs_limit(&vmcL.torque_set[1], 15.0);
    abs_limit(&vmcR.torque_set[0], 15.0);
    abs_limit(&vmcR.torque_set[1], 15.0);
		
    motor[0].ctrl.tor_set = vmcL.torque_set[0];
    motor[1].ctrl.tor_set = vmcL.torque_set[1];
	
    motor[2].ctrl.tor_set = -vmcR.torque_set[0];
    motor[3].ctrl.tor_set = -vmcR.torque_set[1];

	  vTaskDelay(1);
    dm_motor_ctrl_send(&hfdcan1, &motor[0]);
    dm_motor_ctrl_send(&hfdcan1, &motor[1]);
	  vTaskDelay(1);
    dm_motor_ctrl_send(&hfdcan1, &motor[2]);
    dm_motor_ctrl_send(&hfdcan1, &motor[3]);
}

// 腿部电机零输出（急停/保护）
void Leg_zero_output()
{
    for (int i = 0; i < 4; i++) {
        dm_motor_disable(&hfdcan1, &motor[i]);
        vTaskDelay(1);
    }
}

// roll补偿
void roll_Len_hope_calc(float *roll_Len_hope, BodyData_t* body, LegAllDate_t* leg){
    
    // [模式选择] 
    // 1: I+D 适应模式 (积分调平 + 陀螺仪阻尼防抖) <-- 已修改
    // 2: 几何适应 (顺从坡度)
    // 3: 纯增量 (易震荡，作为对比)
    // 0: 关闭
    volatile int mode = 1; 

    // --- 1. 数据获取 ---
    float roll_deg = -(body->bmi088_data->INS_angle[1]); 
    float roll_rad = roll_deg * Angle2Radian;
    // 获取 Roll 轴角速度 (单位: rad/s 或 deg/s，取决于底层，这里假设是 raw 或 rad/s)
    // 注意方向：如果没有翻倍震荡，就不用改符号；如果越震越厉害，把这个符号反一下
    float roll_gyro = -(body->bmi088_data->gyro[1]); 

    float base_target = leg->aim_set.len;
    float l_L0hope = base_target;
    float r_L0hope = base_target;
    const float R_l = 23.2f;

 // === Mode 3 专用 (虽然没用到，保留防报复定义) ===
    static float accum_delta_len = 0.0f; 

    // === 策略 1: I+D 模式 (积分 + 陀螺仪阻尼) ===
    if (mode == 1) {
    
        // 设置死区：Roll角很小时强制认为0，防止积分在平地上微小漂移
        float loop_error = roll_deg;
        if(fabsf(loop_error) < 0.5f) loop_error = 0.0f;

        // 调用标准 PID 计算函数
        // 目标值(set) = 0, 反馈值(ref) = 当前角度
        // 逻辑：Target(0) - Current(Roll) = Error
        float pid_out = PID_calc(&leg->LegRollStabilizePid, loop_error, 0.0f);

        // PID 输出对应总腿长差
        // 分配给左右腿 (注意正负号方向)
        // 假设 Roll > 0 (右倾)，Error < 0，PID_out < 0
        // 期望：右腿伸长(+)顶起来，左腿缩短(-)
        // r_hope = base - pid_out/2 = base - (-val) = base + val (伸长，正确)
        // l_hope = base + pid_out/2 = base + (-val) = base - val (缩短，正确)
        
        l_L0hope = base_target + pid_out * 0.5f;
        r_L0hope = base_target - pid_out * 0.5f;
    } 
    // === 策略 2: 几何适应 (原始逻辑) ===
    else if (mode == 2) {
        // ... (保持原代码不变)
        // ...existing code...
        float l_L0 = leg->LEG_of_L.Len;
        float r_L0 = leg->LEG_of_R.Len;
        float tan_delta_numerator = (r_L0 - l_L0) * cosf(roll_rad) + 2.0f * R_l * sinf(roll_rad);
        float tan_delta_denominator = (l_L0 - r_L0) * sinf(roll_rad) + 2.0f * R_l * cosf(roll_rad);
        float tan_delta = 0.0f;
        if (fabsf(tan_delta_denominator) > 0.001f) {
            tan_delta = tan_delta_numerator / tan_delta_denominator;
        }
        float h = r_L0 * cosf(roll_rad) + R_l * sinf(roll_rad);
        float l_L0d = h;            
        float r_L0d = h - 2.0f * R_l * tan_delta;
        float Delta_L0d = l_L0d - r_L0d;
        float delta_half = Delta_L0d / 2.0f;
        l_L0hope = base_target - delta_half;
        r_L0hope = base_target + delta_half;
        
        l_L0hope = fmaxf(15.0f, fminf(40.0f, l_L0hope));
        r_L0hope = fmaxf(15.0f, fminf(40.0f, r_L0hope));
    }
    // === 策略 3: 纯增量 (旧代码) ===
    else if (mode == 3) {
        // ... (保持原代码不变，作为对比)
        static float accum_delta_len_m3 = 0.0f;
        float DEAD_ZONE = 1.0f;
        float STEP = fabsf(roll_deg)/500.0f;
        if (roll_deg > DEAD_ZONE) accum_delta_len_m3 += STEP;
        else if (roll_deg < -DEAD_ZONE) accum_delta_len_m3 -= STEP;
        accum_delta_len_m3 = ClipFloat(accum_delta_len_m3, -12.0f, 12.0f);
        l_L0hope = base_target - accum_delta_len_m3;
        r_L0hope = base_target + accum_delta_len_m3;
    }

    // 9. 全局安全限幅
    l_L0hope = ClipFloat(l_L0hope, 12.0f, 40.0f);
    r_L0hope = ClipFloat(r_L0hope, 12.0f, 40.0f);
    
    roll_Len_hope[0] = l_L0hope;
    roll_Len_hope[1] = r_L0hope;
}


//离地检测
// 计算机体Z轴加速度（去除重力）
// extern fp32 INS_quat[4];
static float bodyaccel_z_calc(const BodyData_t* body_data)
{
float roll  = body_data->bmi088_data->INS_angle[1] * Angle2Radian;
float pitch = body_data->bmi088_data->INS_angle[2] * Angle2Radian;

float world_accel_z = -sinf(pitch) * body_data->bmi088_data->accel[0] + //x
                       cosf(pitch) * sinf(roll) * body_data->bmi088_data->accel[1] + //y
                       cosf(pitch) * cosf(roll) * body_data->bmi088_data->accel[2];//z

float true_accel_z = world_accel_z - GRAVITY;
    return true_accel_z;
}

//计算驱动轮Z轴加速度
static float wheelaccel_z_calc(const BodyData_t* body_data, LEGData_t* leg_data)
{
    // 区分左右腿索引
    int leg_idx = (leg_data == &Leg_data.LEG_of_L) ? 0 : 1;

    static uint32_t last_time[2] = {0, 0};
    static float last_WofAngle[2] = {0.0f, 0.0f};
    static float last_ang_acc[2] = {0.0f, 0.0f}; 
    static float last_leg_acc[2] = {0.0f, 0.0f}; 
    static float last_leg_velocity_ms[2] = {0.0f, 0.0f};

    // 获取dt
    float dt = DWT_GetDeltaT(&last_time[leg_idx]);
    if (dt <= 0.0f || dt > 0.05f) dt = 0.005f; 

    float body_accel_z = bodyaccel_z_calc(body_data);

    float leg_angle = leg_data->Angle;
    float leg_length = leg_data->Len / 100.0f; 
    float leg_velocity = leg_data->VofLen / 100.0f; 
    float leg_angular_velocity = leg_data->WofAngle;

    // [关键修复]：检查输入是否合法，如果 VMC 算炸了(NaN)，这里强制归零，防止炸全车
    if (!isfinite(leg_velocity)) leg_velocity = 0.0f;
    if (!isfinite(leg_angular_velocity)) leg_angular_velocity = 0.0f;

    float lpf_factor = 0.2f; 

    // --- 腿部角加速度 ---
    float raw_ang_acc = (leg_angular_velocity - last_WofAngle[leg_idx]) / dt;
    last_WofAngle[leg_idx] = leg_angular_velocity;
    
    // 检查滤波器状态是否中毒
    if (!isfinite(last_ang_acc[leg_idx])) last_ang_acc[leg_idx] = 0.0f;
    
    float leg_angular_acceleration = last_ang_acc[leg_idx] * (1.0f - lpf_factor) + raw_ang_acc * lpf_factor;
    last_ang_acc[leg_idx] = leg_angular_acceleration;

    // --- 腿长加速度 L0_ddot ---
    float raw_leg_acc = (leg_velocity - last_leg_velocity_ms[leg_idx]) / dt;
    last_leg_velocity_ms[leg_idx] = leg_velocity; 

    // 检查滤波器状态是否中毒 (NaN latch-up fix)
    if (!isfinite(last_leg_acc[leg_idx])) last_leg_acc[leg_idx] = 0.0f;

    // 如果导数过大(异常跳变)，也进行限幅保护
    if (raw_leg_acc > 500.0f) raw_leg_acc = 500.0f;
    if (raw_leg_acc < -500.0f) raw_leg_acc = -500.0f;

    float leg_linear_acceleration = last_leg_acc[leg_idx] * (1.0f - lpf_factor) + raw_leg_acc * lpf_factor;
    last_leg_acc[leg_idx] = leg_linear_acceleration;

    // --- 合成加速度 ---
    float wheel_accel_z = body_accel_z 
                         - leg_linear_acceleration * cosf(leg_angle)  
                         + 2.0f * leg_velocity * leg_angular_velocity * sinf(leg_angle) 
                         + leg_length * leg_angular_velocity * leg_angular_velocity * cosf(leg_angle) 
                         + leg_length * leg_angular_acceleration * sinf(leg_angle);
    
    // 最终输出保护
    if (!isfinite(wheel_accel_z)) return 0.0f;

    return wheel_accel_z;
}
int j=1;
float vertical_force_motor;
float vertical_force_spring;
// 计算腿部对驱动轮的竖直作用力P
static float P_calc(const LEGData_t* leg_data, vmc_leg_t* vmc, float spring_force_N)
{
    float leg_angle = leg_data->Angle;
    float leg_length = leg_data->Len / 100.0f;

    // 将电机指令还原为物理力 (N)
    // 注意：vmc->F0 通常为负值代表向下推（伸长），此时 leg_thrust 为负
    float leg_thrust = (vmc->F0) * FORCE_UNIT_SCALE;
    float hip_torque = vmc->Tp * TORQUE_UNIT_SCALE;
    if(recover_flag==99)
	{
	leg_thrust=0;
	hip_torque=0;
	}
    if (fabsf(leg_length) < 1e-4f) {
        // 加上气弹簧的竖直分力
        float spring_vertical = spring_force_N * cosf(leg_angle);
        // 原有逻辑返回的是 -leg_thrust*cos (因为thrust负代表推，取反变正代表支持力)
        // 气弹簧也是推力，产生的支持力是正的，所以直接加
        return (-leg_thrust * cosf(leg_angle)) + spring_vertical;
    }

    // 计算电机产生的竖直分量
    // 如下推时，leg_thrust为负，vertical_force为负
    vertical_force_motor = leg_thrust * cosf(leg_angle) + (hip_torque * sinf(leg_angle)) / leg_length;
    
    // 计算气弹簧的竖直分量
    // 气弹簧力是径向向外的推力(Positive)，产生的竖直支持力 = F * cos(theta)
    vertical_force_spring = spring_force_N * cosf(leg_angle);

    // 最终返回总支持力
    // -vertical_force_motor (把负的推力变成正的支持力) + vertical_force_spring (本来就是正的支持力)
    return (-vertical_force_motor)+j*vertical_force_spring;
}


float left_wheel_accel_z ;
float right_wheel_accel_z;
float left_leg_vertical_force;
float right_leg_vertical_force;
// 修改 F_calc 函数，调用 P_calc
static void F_calc(LegAllDate_t* all_data)
{
    // 计算左右驱动轮Z轴加速度
    left_wheel_accel_z = wheelaccel_z_calc(&body_data, &all_data->LEG_of_L);
    right_wheel_accel_z = wheelaccel_z_calc(&body_data, &all_data->LEG_of_R);
    
    // 调用 P_calc 时传入对应的气弹簧力 (Spring_F)
    // Spring_F 在 Leg_data_update 中已经计算好，单位为 N
    left_leg_vertical_force = P_calc(&all_data->LEG_of_L, &vmcL, all_data->Spring_F[0]);
    right_leg_vertical_force = P_calc(&all_data->LEG_of_R, &vmcR, all_data->Spring_F[1]);
    
    // 计算支持力 F = 腿部总竖直力(电机+弹簧) + 轮组重力 + 惯性力
    all_data->touchdown_status.left_wheel_support_force = left_leg_vertical_force + WHEEL_MASS * GRAVITY + WHEEL_MASS * left_wheel_accel_z;
    all_data->touchdown_status.right_wheel_support_force = right_leg_vertical_force + WHEEL_MASS * GRAVITY + WHEEL_MASS * right_wheel_accel_z;
}

//更新离地状态（去抖 + 滞回） 
static void UpdateTouchdownState(LegAllDate_t* all_data)
{
    static float fz_l_filt = 0.0f, fz_r_filt = 0.0f;
    // alpha 越小，滤波越强，延迟越高；alpha 越大，反应越快，噪声越多
    const float alpha = 0.5f;  
    touchdown_result_t* status = &all_data->touchdown_status;

    // 1. 低通滤波
    fz_l_filt = fz_l_filt * (1.0f - alpha) + status->left_wheel_support_force  * alpha;
    fz_r_filt = fz_r_filt * (1.0f - alpha) + status->right_wheel_support_force * alpha;

    // 2. 定义静态计数器
    static uint16_t L_off_cnt = 0, L_on_cnt = 0;
    static uint16_t R_off_cnt = 0, R_on_cnt = 0;

    // --- 左腿独立判断 ---
    if (fz_l_filt < TOUCHDOWN_OFF_FORCE) {
        L_off_cnt++; L_on_cnt = 0;
        if (L_off_cnt >= 25) status->left_state = TD_STATE_AIRBORNE; // 连续50次离地确认
    } else if (fz_l_filt > TOUCHDOWN_ON_FORCE) {
        L_on_cnt++; L_off_cnt = 0;
        if (L_on_cnt >= 25) status->left_state = TD_STATE_GROUNDED; // 连续100次落地确认
    }

    // --- 右腿独立判断 ---
    if (fz_r_filt < TOUCHDOWN_OFF_FORCE) {
        R_off_cnt++; R_on_cnt = 0;
        if (R_off_cnt >= 25) status->right_state = TD_STATE_AIRBORNE;
    } else if (fz_r_filt > TOUCHDOWN_ON_FORCE) {
        R_on_cnt++; R_off_cnt = 0;
        if (R_on_cnt >= 25) status->right_state = TD_STATE_GROUNDED;
    }

    // --- 3. 整车逻辑切换：一脚离地则离地，双脚落地才算落地 ---
    if (status->state == TD_STATE_GROUNDED) {
        // 当前是【着地】状态：只要任意一条腿离地，就切换到【离地】
        if (status->left_state == TD_STATE_AIRBORNE || status->right_state == TD_STATE_AIRBORNE) {
            status->state = TD_STATE_AIRBORNE;
        }
    } else {
        // 当前是【离地】状态：必须两条腿都【着地】，才切换回【着地】
        if (status->left_state == TD_STATE_GROUNDED && status->right_state == TD_STATE_GROUNDED) {
            status->state = TD_STATE_GROUNDED;
        }
    }
}
extern float vel_residual;
// 离地检测更新
void Touchdown_Detection_Update(LegAllDate_t* all_data)
{
    //计算支持力
    F_calc(all_data);
    // if (vel_residual > 0.15) {
    //     all_data->touchdown_status.state = TD_STATE_GROUNDED;     // 着地状态
    // }
    //更新状态
    UpdateTouchdownState(all_data);

	// 留着接口暂时不用
    // 根据 all_data->touchdown_status.state ，如果是TD_STATE_AIRBORNE执行相应操作

}
float target_angle_neg_0_6=-0.1;
//恢复行为
float rs_0_cnt=0,rs_3_cnt=0,rs_4_cnt=0;
void rosovemode(){
    // 1. 安全双重检查：如果回到了安全档位，立即停止
    if(ControlMode == 1)//key
    {
        if(leg_mode==0&&chassis_mode==0)
        {
            MotorCtrl_Clear();  
            MotorCtrlSend();
            firstflag = 1;
            recover_flag = -99;
            Len_L_flag = 0; Len_R_flag = 0;
            cnttt = 0; rs_0_cnt = 0;rs_3_cnt=0;
            return;
        }
    }
    else
    {
        if (Leg_data.Leg_RC->rc.s[1]==2)
        {
            MotorCtrl_Clear();  
            MotorCtrlSend();
            firstflag = 1;
            recover_flag = -99;
            Len_L_flag = 0; Len_R_flag = 0;
            cnttt = 0; rs_0_cnt = 0;rs_3_cnt=0;
            return;
        }
    }
    if (recover_flag == -99) {
        // 遥控器已经离开档位2,开始恢复
        recover_flag = 0; // 进入轨迹规划阶段
        firstflag = 1;
		MotorCtrl_Clear();
    }
//规整左右腿角度到0-2PI范围内
    current_angle_L = (Leg_data.LEG_of_L.Angle < 0) ? (Leg_data.LEG_of_L.Angle + 2*PI) : Leg_data.LEG_of_L.Angle;
    current_angle_R = (Leg_data.LEG_of_R.Angle < 0) ? (Leg_data.LEG_of_R.Angle + 2*PI) : Leg_data.LEG_of_R.Angle;

    L_target_angle_1 = L_target_ecd +2*PI;
    R_target_angle_1 = R_target_ecd +2*PI;

    //检测是否大翻到，哪种情况
    if(firstflag){
        if(body_data.bmi088_data->INS_angle[2]>90&&body_data.bmi088_data->INS_angle[2]<180)    recover_flag=-1;
        else if(body_data.bmi088_data->INS_angle[2]<-90&&body_data.bmi088_data->INS_angle[2]>-180)    recover_flag=-2;
        firstflag=0;
    }
    float picha =PID_calc(&Leg_data.LegPichaPid, (Leg_data.LEG_of_L.Angle - Leg_data.LEG_of_R.Angle), 0);

    //情况2翻转阶段
    if(recover_flag==-2){
//        MotorCtrl_Clear();
        MotorCtrl_kdSet(5.0f);
        MotorCtrl_velSet(-40.0f, -40.0f, 40.0f, 40.0f);
        MotorCtrlSend();
        if(fabs(body_data.bmi088_data->INS_angle[2]) < 30) recover_flag = -3;
        return;
    }
    //情况1
    else if(recover_flag==-1){
        
        MotorCtrl_kdSet(5.0f);
        MotorCtrl_velSet(40.0f, 40.0f, -40.0f, -40.0f);
        MotorCtrlSend();
        if(fabs(body_data.bmi088_data->INS_angle[2]) < 30) recover_flag = 0;
        return;
    }
	
//	else if(recover_flag==-3){
//	    MotorCtrl_Clear();
//	    MotorCtrlSend();
//		rs_3_cnt++;
//		if(rs_3_cnt>300)
//			recover_flag=0;
//	}
	
	
	
	
    //轨迹规划阶段
    else if(recover_flag==0){
        rs_0_cnt++;

        if(Len_L_flag == 0){
            if (current_angle_L <= L_target_angle_1){
                MotorCtrl_velSet(-40.0f, -40.0f, 0.0f, 0.0f);
            }
            else{
                Len_L_flag = 1;
                MotorCtrl_velSet(0.0f, 0.0f, 0.0f, 0.0f);
            }
            if(fabs(current_angle_L - L_target_angle_1) < 0.2f){
                Len_L_flag = 1;
                MotorCtrl_velSet(0.0f, 0.0f, 0.0f, 0.0f);
            }
        }
        else if(Len_L_flag == 1 && Len_R_flag == 0){
            if (current_angle_R <= R_target_angle_1){
                MotorCtrl_velSet(0.0f, 0.0f, 40.0f, 40.0f);
            }
            else{
                Len_R_flag = 1;
                MotorCtrl_velSet(0.0f, 0.0f, 0.0f, 0.0f);
            }
            if(fabs(current_angle_R - R_target_angle_1) < 0.2f){
                Len_R_flag = 1;
                MotorCtrl_velSet(0.0f, 0.0f, 0.0f, 0.0f);
            }
        }

        MotorCtrl_kdSet(5.0f);  // kp/pos/tor已经在Clear或初始化时是0，只需设kd
        MotorCtrlSend();

        if(Len_L_flag==1 && Len_R_flag==1){
        recover_flag=1;
		Leg_data.aim_set.len=18;
            MotorCtrl_Clear();
        }
        return;
    }

		
//			else if(recover_flag==-4){
//	    MotorCtrl_Clear();
//	    MotorCtrlSend();
//		rs_4_cnt++;
//		if(rs_4_cnt>100)
//			recover_flag=1;
//	}
    // recover_flag==1/2：收腿起立，力矩模式
    else if(recover_flag==1){
			rs_4_cnt=0;
    rs_0_cnt=0;
    cnttt++;
	
//这是加气弹簧的
	vmcL.F0 = -PID_calc(&Leg_data.Leg_Len_distance_Pid_L,Leg_data.LEG_of_L.Len,15)*0.55+Leg_data.Spring_F[0]*0.03;
	vmcR.F0 = -PID_calc(&Leg_data.Leg_Len_distance_Pid_R,Leg_data.LEG_of_R.Len,15)*0.55+Leg_data.Spring_F[1]*0.03;
//	vmcL.F0 = -PID_calc(&Leg_data.Leg_Len_distance_Pid_L,Leg_data.LEG_of_L.Len,17)*0.7;
//	vmcR.F0 = -PID_calc(&Leg_data.Leg_Len_distance_Pid_R,Leg_data.LEG_of_R.Len,17)*0.7;

	vmcL.Tp = -0.02;
	vmcR.Tp = -0.02;

	float angle_e_l=fabs(0-body_data.uprightRodAngle_L);
	float angle_e_r=fabs(0-body_data.uprightRodAngle_R);
		
    if(body_data.average_LegLen<16)
	{
        recover_flag=2;
//		Leg_data.aim_set.len=17;
        recover_cnt=0;
//		k=HAL_GetTick();

	}
}
//往前转一点
	else if (recover_flag==2){
			target_angle_neg_0_6=-0.05;
//        target_angle_neg_0_6 = 0.15f;
        // 如果用 current_angle_L (0~2PI)，目标大约是 5.683
        float target_angle_norm = 2*PI - 0.6f;

        // 执行速度控制
        MotorCtrl_kdSet(5.0f);
        MotorCtrl_velSet(-20.0f, -20.0f, 20.0f, 20.0f);
        MotorCtrlSend();

        // 检查是否到达目标角度 (使用差值判断)
        // 注意：Leg_data.LEG_of_L.Angle 是原始带符号角度
        if(fabs(Leg_data.LEG_of_L.Angle - target_angle_neg_0_6) < 0.02f) 
        {
            recover_flag = 3; // 跳转到原来的起立步骤
			Leg_data.aim_set.len=15;
            MotorCtrl_Clear();
	
        }
        
        // 超时保护或者其他退出条件建议加上，防止死锁
        // e.g. if(cnttt > 1000) recover_flag = 3; 
        return; 
        }

    VMC_calc_2(&vmcR);
    VMC_calc_2(&vmcL);
    abs_limit(&vmcL.torque_set[0], 15.0);
    abs_limit(&vmcL.torque_set[1], 15.0);
    abs_limit(&vmcR.torque_set[0], 15.0);
    abs_limit(&vmcR.torque_set[1], 15.0);

    check_angle_in();
    MotorCtrl_torSet(vmcL.torque_set[0], vmcL.torque_set[1],
                     -vmcR.torque_set[0], -vmcR.torque_set[1]);
    MotorCtrlSend();
}
void gas_spring_init(GasSpringConfig *cfg) {
    // 在此处填入你的实际测量参数
    cfg->L_thigh = 0.21f;
    cfg->L_shank = 0.28f;
    cfg->r1_x = 0.20f;
    cfg->r1_y = 0.05f;     // 注意：此处填偏置的绝对值，假设偏置增加了力臂
    cfg->r2 = 0.04863f;
    cfg->F_gas =300.0f;

    // 预计算常量，减少循环中的乘法运算
    cfg->_Lt2_plus_Ls2 = (cfg->L_thigh * cfg->L_thigh) + (cfg->L_shank * cfg->L_shank);
    cfg->_2_Lt_Ls = 2.0f * cfg->L_thigh * cfg->L_shank;
}

float get_foot_force(GasSpringConfig *cfg, float l_leg) {
    // --- Step A: 输入限幅 (物理保护) ---
    // 防止腿长超出机械死点，导致 sqrt 出现负数
    float min_l = fabsf(cfg->L_thigh - cfg->L_shank) + 0.01f;
    float max_l = (cfg->L_thigh + cfg->L_shank) - 0.01f;
    
    if (l_leg < min_l) l_leg = min_l;
    if (l_leg > max_l) l_leg = max_l;

    // --- Step B: 逆运动学 (求三角函数值) ---
    // 余弦定理: c^2 = a^2 + b^2 - 2ab*cos(theta)
    // cos_theta = (Lt^2 + Ls^2 - L_leg^2) / 2*Lt*Ls
    float cos_theta = (cfg->_Lt2_plus_Ls2 - (l_leg * l_leg)) / cfg->_2_Lt_Ls;
    
    // 再次钳位 cos_theta，防止浮点误差导致超出 [-1, 1]
    if (cos_theta > 1.0f) cos_theta = 1.0f;
    if (cos_theta < -1.0f) cos_theta = -1.0f;

    // 直接计算 sin_theta，避免调用 slower acos() 和 sin()
    float sin_theta = sqrtf(1.0f - cos_theta * cos_theta);
    
    // 防止除零错误 (腿完全折叠或伸直时 sin 接近 0)
    if (sin_theta < 0.001f) sin_theta = 0.001f;

    // --- Step C: 计算气弹簧当前长度 ---
    // 基于向量几何: L_spring = sqrt( (r1x + r2*cos)^2 + (r1y + r2*sin)^2 )
    float term_x = cfg->r1_x + cfg->r2 * cos_theta;
    float term_y = cfg->r1_y + cfg->r2 * sin_theta;
    float l_spring = sqrtf(term_x * term_x + term_y * term_y);

    // --- Step D: 计算膝关节力矩 (Torque) ---
    // Formula: Tau = (F / L_spring) * (r1x * r2 * sin + r1y * r2 * cos)
    // 这里的 (r1y * cos) 是偏置带来的增益项
    float moment_arm_factor = (cfg->r1_x * sin_theta) + (cfg->r1_y * cos_theta);
    float torque = (cfg->F_gas * cfg->r2 / l_spring) * moment_arm_factor;

    // --- Step E: 雅可比映射 (Torque -> Foot Force) ---
    // F_foot = Tau * (L_leg / (Lt * Ls * sin_theta))
    float jacobian_inv = l_leg / (cfg->L_thigh * cfg->L_shank * sin_theta);
    float f_foot = torque * jacobian_inv;
//	
//	if((Leg_data.aim_set.len-l_leg)>0){
//		f_foot=0.1*(Leg_data.aim_set.len-l_leg);
//		
//	}
	
    return f_foot;
}

//重新使能电机
void recover_motor(void)
{
	if(ControlMode == 0)
	{
		if(Leg_data.Leg_RC->rc.ch[4]<-600)
		{
			 MotorCtrl_Clear();
			 osDelay(3);
			 dm_motor_clear_err(&hfdcan1, &motor[0]);
			 dm_motor_clear_err(&hfdcan1, &motor[1]);
			 dm_motor_clear_err(&hfdcan1, &motor[2]);
			 dm_motor_clear_err(&hfdcan1, &motor[3]);
			 osDelay(3);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_L_f]);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_L_b]);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_R_f]);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_R_b]);
			 osDelay(3);
			 MotorCtrlSend();		
		}
	}
	
	  if(ControlMode == 1)//key
	{
		if(gimbal_data.rc_data.rc_key_v==32)//ctrl
		{
			 leg_mode = 0;
			 wheel_mode = 0;
			 chassis_mode = 0;
			 MotorCtrl_Clear();
			 osDelay(3);
			 dm_motor_clear_err(&hfdcan1, &motor[0]);
			 dm_motor_clear_err(&hfdcan1, &motor[1]);
			 dm_motor_clear_err(&hfdcan1, &motor[2]);
			 dm_motor_clear_err(&hfdcan1, &motor[3]);
			 osDelay(3);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_L_f]);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_L_b]);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_R_f]);
			 dm_motor_enable(&hfdcan1, &motor[Moter_leg_R_b]);
			 osDelay(3);
			 MotorCtrlSend();		
		}

	}
	
	
}

void reset_all(void){
    // 1. 恢复流程标志位重置
    Leg_data.if_angle_out_of_control = true; // 重置时默认视为未受控，需走恢复流程
    recover_flag = -99;
    firstflag = 1;
    Len_L_flag = 0;
    Len_R_flag = 0;
    cnttt = 0;
    rs_0_cnt = 0;
    recover_cnt=0;
	rs_3_cnt=0;
	rs_4_cnt=0;
    // 2. 运动控制目标重置 
//    Leg_data.aim_vel = 0.0f;
//    Leg_data.aim_w = 0.0f;
//    Leg_data.aim_dist = body_data.kalman_dist; // 重置位置积分为当前位置
    
    // 3. 角度目标重置
    // 重置为当前yaw轴角度，防止起来后猛转
//    Leg_data.aim_angle = body_data.bmi088_data->INS_angle[0] * Angle2Radian; 
//    
    // 4. 跳跃/特殊动作标志位
    jump_flag = 0;
    jump_cnt = 0;
    
    // 5. PID 清除 留个接口
    
    // 6. 强制停止轮子和底盘模式 
    if(ControlMode == 1) {
        leg_mode = 0;
        wheel_mode = 0;
        chassis_mode = 0;
    }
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