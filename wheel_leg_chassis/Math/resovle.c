#include "resolve.h"
#include <math.h>
#include <stdio.h> 
#include "usbd_cdc_if.h"
#include "bsp_dwt.h"
#include "motor_task.h"

float LQR_simple[4] = {-0.239046f,  -0.394775f,  -27.1514f,  -4.05916f};
// 高精度快速平方根计算
float fast_sqrt_accurate(float x)
{
    // 处理特殊情况
    if (x == 0.0f) return 0.0f;
    if (x < 0.0f) return 0.0f / 0.0f; // 返回NaN
    
    // 计算平方根倒数
    union {
        float f;
        uint32_t i;
    } conv = {.f = x};
    
    conv.i = 0x5f3759df - (conv.i >> 1);
    float y = conv.f;
    
    // 两次牛顿迭代法提高精度
    float xhalf = 0.5f * x;
    y = y * (1.5f - (xhalf * y * y));
    y = y * (1.5f - (xhalf * y * y));
    
    // 计算平方根
    return x * y;
}

/**
 * ForwardKinematicsSolution 函数，用于腿部的正向运动学计算
 * @param leg 腿部数据指针
 */

// 角度转弧度
static float deg_to_rad(float deg) {
	return deg * (3.1415926f / 180.0f);
}

// 弧度转角度
static float rad_to_deg(float rad) {
	return rad * (180.0f / 3.1415926f);
}

//轮心 (x,y)
//        /\
//       /  \
//   s3 /    \ s4
//     /      \
//    /        \
//  A(xa,ya)   B(xb,yb)
//   |          |
//   | s1       | s2
//   |__________|
//基座1       基座2 (距离LofP)


void ForwardKinematicsSolution_L(LEGData_t* leg)
{
	static fp32 real_time = 0;
	static uint32_t last_time = 0;
	static fp32 last_angle;
	
//	if(leg->motor_2->para.pos>0){
//		leg->s1 = (12.5 - leg->motor_2->para.pos + (12.5 + L_Big_zero)) * twelve2PI;
//	}
//	else if(leg->motor_2->para.pos<=0){
//		leg->s1 = -(leg->motor_2->para.pos - L_Big_zero) * twelve2PI;
//	}

//	if(leg->motor_1->para.pos>0){
//		leg->s2 = -(12.5 - leg->motor_1->para.pos + (12.5 + L_Small_zero)) * twelve2PI;
//	}
//	else if(leg->motor_1->para.pos<=0){
//		leg->s2 = (leg->motor_1->para.pos - L_Small_zero) * twelve2PI;
//	}
		if(leg->motor_2->para.pos>0){
			leg->s1 = -(leg->motor_2->para.pos-L_Big_zero) * twelve2PI;
		}
		else if(leg->motor_2->para.pos<=0){
			leg->s1 = -(leg->motor_2->para.pos - L_Big_zero) * twelve2PI;
			if(leg->s1<-PI)leg->s1+=2*PI;
			if(leg->s1>PI)leg->s1-=2*PI;
		}

		if(leg->motor_1->para.pos>0){
			leg->s2 = (leg->motor_1->para.pos-L_Small_zero) * twelve2PI;
		}
		else if(leg->motor_1->para.pos<=0){
			leg->s2 = (leg->motor_1->para.pos - L_Small_zero) * twelve2PI;
			if(leg->s2<-PI)leg->s2+=2*PI;
			if(leg->s2>PI)leg->s2-=2*PI;
		}    // 计算 xa，即大臂长度乘以 s1 的余弦值
		
     leg->xa = -leg->LofBig * cosf(leg->s1);
    // 计算 xb，即大臂长度乘以 s2 的余弦值加上中间长度
     leg->xb = leg->LofBig * cosf(leg->s2) + leg->LofP;
    // 计算 ya，即大臂长度乘以 s1 的正弦值
     leg->ya = leg->LofBig * sinf(leg->s1);
    // 计算 yb，即大臂长度乘以 s2 的正弦值
     leg->yb = leg->LofBig * sinf(leg->s2);
	
	    // 计算 A 为 xb 减去 xa
     leg->A =  leg->xb - leg->xa;
    // 计算 B 为 yb 减去 ya
     leg->B =  leg->yb - leg->ya;
    // 计算 A 的平方
     float A2 =  leg->A * leg->A;
    // 计算 B 的平方
     float B2 =  leg->B * leg->B;

    // 计算 AB 的平方（A2 + B2）
     float AB2 = (A2 + B2);
    // 计算 C 为 AB 的平方除以 2 倍小臂长度
    float C = ( AB2) / (2 * leg->LofSmall);
    // 计算 C 的平方
    float C2 = C * C;
    // 计算 SQ，即对 AB2 减去 C2 开平方根
    float SQ;
    SQ = sqrtf(AB2 - C2);
	
    leg->M = (leg->B + SQ) / (leg->A + C);
    leg->N = (leg->B + SQ) / (leg->A - C);

    leg->s3 = 2 * atan(leg->M);
    leg->s4 = 2 * atan(leg->N);
    leg->x = leg->xa + cosf(leg->s3) * leg->LofSmall;
    leg->y = leg->ya + sinf(leg->s3) * leg->LofSmall;

    leg->Len = sqrtf((leg->x - WheelX0) * (leg->x - WheelX0) + leg->y  * leg->y);
    leg->Angle = HalfOfPi - atan2(leg->y , leg->x - WheelX0);
	if(leg->Angle>PI){
		leg->Angle -= 2*PI;
	}else if(leg->Angle<-PI){
		leg->Angle += 2*PI;
	}
    leg->sina = sinf(leg->Angle);
    leg->cosa = cosf(leg->Angle);
    leg->VofLen = -(leg->vx * leg->sina + leg->vy * leg->cosa);
	real_time = DWT_GetDeltaT(&last_time); 
	if(real_time>0.1) return;
	leg->WofAngle = (leg->Angle - last_angle) / real_time;
	
	static float last_WofAngle;
	leg->WofAngle = low_filter * last_WofAngle + (1-low_filter)*leg->WofAngle;
	last_WofAngle = leg->WofAngle;
//    leg->WofAngle = (leg->vx * leg->cosa + leg->vy * leg->sina) / leg->Len * 100 ;
	last_angle = leg->Angle;
}


void ForwardKinematicsSolution_R(LEGData_t* leg)
{
	static fp32 real_time = 0;
	static uint32_t last_time = 0;
	static fp32 last_angle;
		if(leg->motor_2->para.pos>0){
			leg->s1 = (leg->motor_2->para.pos-R_Big_zero) * twelve2PI;
		}
		else if(leg->motor_2->para.pos<=0){
			leg->s1 = (leg->motor_2->para.pos - R_Big_zero) * twelve2PI;
			if(leg->s1<-PI)leg->s1+=2*PI;
			if(leg->s1>PI)leg->s1-=2*PI;
		}

		if(leg->motor_1->para.pos>0){
			leg->s2 = (leg->motor_1->para.pos-R_Small_zero) * twelve2PI;
		}
		else if(leg->motor_1->para.pos<=0){
			leg->s2 = (leg->motor_1->para.pos - R_Small_zero) * twelve2PI;
			if(leg->s2<-PI)leg->s2+=2*PI;
			if(leg->s2>PI)leg->s2-=2*PI;		
		}			
	
    // 计算 xa，即大臂长度乘以 s1 的余弦值
     leg->xa = -leg->LofBig * cosf(leg->s1);
    // 计算 xb，即大臂长度乘以 s2 的余弦值加上中间长度
     leg->xb = leg->LofBig * cosf(leg->s2) + leg->LofP;
    // 计算 ya，即大臂长度乘以 s1 的正弦值
     leg->ya = leg->LofBig * sinf(leg->s1);
    // 计算 yb，即大臂长度乘以 s2 的正弦值
     leg->yb = -leg->LofBig * sinf(leg->s2);
	
	    // 计算 A 为 xb 减去 xa
     leg->A =  leg->xb - leg->xa;
    // 计算 B 为 yb 减去 ya
     leg->B =  leg->yb - leg->ya;
    // 计算 A 的平方
     float A2 =  leg->A * leg->A;
    // 计算 B 的平方
     float B2 =  leg->B * leg->B;

    // 计算 AB 的平方（A2 + B2）
     float AB2 = (A2 + B2);
    // 计算 C 为 AB 的平方除以 2 倍小臂长度
    float C = ( AB2) / (2 * leg->LofSmall);
    // 计算 C 的平方
    float C2 = C * C;
    // 计算 SQ，即对 AB2 减去 C2 开平方根
    float SQ;
    SQ = sqrtf(AB2 - C2);
	
    leg->M = (leg->B + SQ) / (leg->A + C);
    leg->N = (leg->B + SQ) / (leg->A - C);

    leg->s3 = 2 * atan(leg->M);
    leg->s4 = 2 * atan(leg->N);
    leg->x = leg->xa + cosf(leg->s3) * leg->LofSmall;
    leg->y = leg->ya + sinf(leg->s3) * leg->LofSmall;

    leg->Len = sqrtf((leg->x - WheelX0) * (leg->x - WheelX0) + leg->y  * leg->y);
    leg->Angle = HalfOfPi - atan2(leg->y , leg->x - WheelX0);
	if(leg->Angle>PI){
		leg->Angle -= 2*PI;
	}else if(leg->Angle<-PI){
		leg->Angle += 2*PI;
	}
    leg->sina = sinf(leg->Angle);
    leg->cosa = cosf(leg->Angle);
    leg->VofLen = leg->vx * leg->sina + leg->vy * leg->cosa;
    real_time = DWT_GetDeltaT(&last_time); 
	if(real_time>0.1) return;
	leg->WofAngle = (leg->Angle - last_angle) / real_time;
	static float last_WofAngle;
	leg->WofAngle = low_filter * last_WofAngle + (1-low_filter)*leg->WofAngle;
	last_WofAngle = leg->WofAngle;

//    leg->WofAngle = (leg->vx * leg->cosa + leg->vy * leg->sina) / leg->Len * 100;
	last_angle = leg->Angle;
}

// 雅可比转换
void Jacobian(float Fx, float Fy, LEGData_t* leg)
{
    float sin_3 = sinf(leg->s3);
    float sin_4 = sinf(leg->s4);
    float cos_3 = cosf(leg->s3);
    float cos_4 = cosf(leg->s4);
    float sin_1_3 = sinf(leg->s1 - leg->s3);
    float sin_2_4 = sinf(leg->s2 - leg->s4);
    float sin_3_4 = sinf(leg->s3 - leg->s4);

    float l1 = leg->LofBig;
    float l2 = leg->LofBig;

    float w1 = (leg->motor_1->para.vel * 0.01745f);
    float w2 = (leg->motor_2->para.vel * 0.01745f);

    leg->VData.vecX = l1 * 0.01f * (sin_1_3) * (Fy * cos_4 - Fx * sin_4) / (-sin_3_4);
    leg->VData.vecY = l2 * 0.01f * (sin_2_4) * (Fy * cos_3 - Fx * sin_3) / (sin_3_4);

    leg->vx = (-l2 * w2 * sin_3 * sin_2_4 + l1 * w1 * sin_4 * sin_1_3) / sin_3_4;
    leg->vy = (-l1 * w1 * cos_4 * sin_1_3 + l2 * w2 * cos_3 * sin_2_4) / sin_3_4;
}

void VMC_init(vmc_leg_t *vmc)//给杆长赋值
{
	vmc->l5=0.0f;//AE长度 //单位为m
	vmc->l1=0.21f;//单位为m
	vmc->l2=0.25f;//单位为m
	vmc->l3=0.25f;//单位为m
	vmc->l4=0.21f;//单位为m
}

void VMC_calc_1_right(vmc_leg_t *vmc,const bmi088_real_data_t *ins,float dt)//计算theta和d_theta给lqr用，同时也计算腿长L0
{		
		static float PitchR=0.0f;
	  static float PithGyroR=0.0f;
	  PitchR=ins->INS_angle[2];
	  PithGyroR=ins->gyro[0];
	
	  vmc->YD = vmc->l4*sinf(vmc->phi4);//D的y坐标
	  vmc->YB = vmc->l1*sinf(vmc->phi1);//B的y坐标
	  vmc->XD = vmc->l5 + vmc->l4*cosf(vmc->phi4);//D的x坐标
	  vmc->XB = vmc->l1*cosf(vmc->phi1); //B的x坐标
			
		vmc->lBD = sqrt((vmc->XD - vmc->XB)*(vmc->XD - vmc->XB) + (vmc->YD -vmc-> YB)*(vmc->YD - vmc->YB));
	
	  vmc->A0 = 2*vmc->l2*(vmc->XD - vmc->XB);
		vmc->B0 = 2*vmc->l2*(vmc->YD - vmc->YB);
		vmc->C0 = vmc->l2*vmc->l2 + vmc->lBD*vmc->lBD - vmc->l3*vmc->l3;
		vmc->phi2 = 2*atan2f((vmc->B0 + sqrt(vmc->A0*vmc->A0 + vmc->B0*vmc->B0 - vmc->C0*vmc->C0)),vmc->A0 + vmc->C0);			
	  vmc->phi3 = atan2f(vmc->YB-vmc->YD+vmc->l2*sinf(vmc->phi2),vmc->XB-vmc->XD+vmc->l2*cosf(vmc->phi2));

	  //C点直角坐标
		vmc->XC = vmc->l1*cosf(vmc->phi1) + vmc->l2*cosf(vmc->phi2);
		vmc->YC = vmc->l1*sinf(vmc->phi1) + vmc->l2*sinf(vmc->phi2);
		//C点极坐标
		vmc->L0 = sqrt((vmc->XC - vmc->l5/2.0f)*(vmc->XC - vmc->l5/2.0f) + vmc->YC*vmc->YC);
		
	  vmc->phi0 = atan2f(vmc->YC,(vmc->XC - vmc->l5/2.0f));//phi0用于计算lqr需要的theta		
	  vmc->alpha=pi/2.0f-vmc->phi0 ;
		
		if(vmc->first_flag==0)
		{
			vmc->last_phi0=vmc->phi0 ;
			vmc->first_flag=1;
		}
		vmc->d_phi0=(vmc->phi0-vmc->last_phi0)/dt;//计算phi0变化率，d_phi0用于计算lqr需要的d_theta
		vmc->d_alpha=0.0f-vmc->d_phi0 ;
		
		vmc->theta=pi/2.0f-PitchR-vmc->phi0;//得到状态变量1
		vmc->d_theta=(-PithGyroR-vmc->d_phi0);//得到状态变量2
		
		vmc->last_phi0=vmc->phi0 ;
    
		vmc->d_L0=(vmc->L0-vmc->last_L0)/dt;//腿长L0的一阶导数
		vmc->dd_L0=(vmc->d_L0-vmc->last_d_L0)/dt;//腿长L0的二阶导数
		
		vmc->last_d_L0=vmc->d_L0;
		vmc->last_L0=vmc->L0;
		
		vmc->dd_theta=(vmc->d_theta-vmc->last_d_theta)/dt;
		vmc->last_d_theta=vmc->d_theta;
}

void VMC_calc_1_left(vmc_leg_t *vmc,const bmi088_real_data_t *ins,float dt)//计算theta和d_theta给lqr用，同时也计算腿长L0
{		
	  static float PitchR=0.0f;
	  static float PithGyroR=0.0f;
	  PitchR=ins->INS_angle[2];
	  PithGyroR=ins->gyro[0];
	
	  vmc->YD = vmc->l4*sinf(vmc->phi4);//D的y坐标
	  vmc->YB = vmc->l1*sinf(vmc->phi1);//B的y坐标
	  vmc->XD = vmc->l5 + vmc->l4*cosf(vmc->phi4);//D的x坐标
	  vmc->XB = vmc->l1*cosf(vmc->phi1); //B的x坐标
			
		vmc->lBD = sqrt((vmc->XD - vmc->XB)*(vmc->XD - vmc->XB) + (vmc->YD -vmc-> YB)*(vmc->YD - vmc->YB));
	
	  vmc->A0 = 2*vmc->l2*(vmc->XD - vmc->XB);
		vmc->B0 = 2*vmc->l2*(vmc->YD - vmc->YB);
		vmc->C0 = vmc->l2*vmc->l2 + vmc->lBD*vmc->lBD - vmc->l3*vmc->l3;
		vmc->phi2 = 2*atan2f((vmc->B0 + sqrt(vmc->A0*vmc->A0 + vmc->B0*vmc->B0 - vmc->C0*vmc->C0)),vmc->A0 + vmc->C0);			

	  vmc->phi3 = atan2f(vmc->YB-vmc->YD+vmc->l2*sinf(vmc->phi2),vmc->XB-vmc->XD+vmc->l2*cosf(vmc->phi2));

	  //C点直角坐标
		vmc->XC = vmc->l1*cosf(vmc->phi1) + vmc->l2*cosf(vmc->phi2);
		vmc->YC = vmc->l1*sinf(vmc->phi1) + vmc->l2*sinf(vmc->phi2);
		//C点极坐标
		vmc->L0 = sqrt((vmc->XC - vmc->l5/2.0f)*(vmc->XC - vmc->l5/2.0f) + vmc->YC*vmc->YC);
		
	  vmc->phi0 = atan2f(vmc->YC,(vmc->XC - vmc->l5/2.0f));//phi0用于计算lqr需要的theta		
	  vmc->alpha=pi/2.0f-vmc->phi0 ;
		
		if(vmc->first_flag==0)
		{
			vmc->last_phi0=vmc->phi0 ;
			vmc->first_flag=1;
		}
		vmc->d_phi0=(vmc->phi0-vmc->last_phi0)/dt;//计算phi0变化率，d_phi0用于计算lqr需要的d_theta
		vmc->d_alpha=0.0f-vmc->d_phi0 ;
		
		vmc->theta=pi/2.0f-PitchR-vmc->phi0;//得到状态变量1
		vmc->d_theta=(-PithGyroR-vmc->d_phi0);//得到状态变量2
		
		vmc->last_phi0=vmc->phi0 ;
    
		vmc->d_L0=(vmc->L0-vmc->last_L0)/dt;//腿长L0的一阶导数
		vmc->dd_L0=(vmc->d_L0-vmc->last_d_L0)/dt;//腿长L0的二阶导数
		
		vmc->last_d_L0=vmc->d_L0;
		vmc->last_L0=vmc->L0;
		
		vmc->dd_theta=(vmc->d_theta-vmc->last_d_theta)/dt;
		vmc->last_d_theta=vmc->d_theta;
}

void VMC_calc_2(vmc_leg_t *vmc)//计算期望的关节输出力矩
{
		vmc->j11 = (vmc->l1*sinf(vmc->phi0-vmc->phi3)*sinf(vmc->phi1-vmc->phi2))/sinf(vmc->phi3-vmc->phi2);
		vmc->j12 = (vmc->l1*cosf(vmc->phi0-vmc->phi3)*sinf(vmc->phi1-vmc->phi2))/(vmc->L0*sinf(vmc->phi3-vmc->phi2));
		vmc->j21 = (vmc->l4*sinf(vmc->phi0-vmc->phi2)*sinf(vmc->phi3-vmc->phi4))/sinf(vmc->phi3-vmc->phi2);
		vmc->j22 = (vmc->l4*cosf(vmc->phi0-vmc->phi2)*sinf(vmc->phi3-vmc->phi4))/(vmc->L0*sinf(vmc->phi3-vmc->phi2));
	
		vmc->torque_set[0]=vmc->j11*vmc->F0+vmc->j12*vmc->Tp;//得到RightFront的输出轴期望力矩，F0为五连杆机构末端沿腿的推力 
		vmc->torque_set[1]=vmc->j21*vmc->F0+vmc->j22*vmc->Tp;//得到RightBack的输出轴期望力矩，Tp为沿中心轴的力矩 
}

float LQR_K_calc(float *coe,float len)
{
  return coe[0]*len*len*len+coe[1]*len*len+coe[2]*len+coe[3];
}
