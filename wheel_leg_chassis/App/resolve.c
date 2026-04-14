#include "resolve.h"
#include "motor_task.h"

const float MatKLeg   = -0.05f;//-0.08f; 
const float MatKWheel = -1.6f;
float LqrMatK[12] =
{
	
//-0.978444f,  -0.851829f,  -37.6034f,  -10.6519f,  -1.3286f,  -0.466727f,  
//0.0242568f,  0.0146132f,  0.492272f,  0.142845f,  -11.9092f,  -0.990066f   
//-0.56521f,  -0.575924f,  -28.8871f,  -8.0971f,  -1.03666f,  -0.356205f,  
//0.0109274f,  0.00828999f,  0.3f,  0.0865669f,  -11.9157f,  -0.992494f 
-0.56556f,  -0.576178f,  -28.8959f,  -8.09966f,  -1.1932f,  -0.365313f,  
0.00562482f,  0.00432218f,  0.157839f,  0.0455405f,  -26.6607f,  -1.48761f 

};
/**
 * ForwardKinematicsSolution 函数，用于腿部的正向运动学计算
 * @param leg 腿部数据指针
 */

void ForwardKinematicsSolution(LEGData_t* leg)
{
       // 将电机 0 的角度赋值给 leg 的 s1
    leg->s1 = (180-leg->motor_1->angle)*Angle2Radian;
    // 将电机 1 的角度赋值给 leg 的 s2
    leg->s2 = (-leg->motor_2->angle)*Angle2Radian;

    // 计算 xa，即大臂长度乘以 s1 的余弦值
     float xa = leg->LofBig * arm_cos_f32(leg->s1);
    // 计算 xb，即大臂长度乘以 s2 的余弦值加上中间长度
     float xb = leg->LofBig * arm_cos_f32(leg->s2) + leg->LofP;
    // 计算 ya，即大臂长度乘以 s1 的正弦值
     float ya = leg->LofBig * arm_sin_f32(leg->s1);
    // 计算 yb，即大臂长度乘以 s2 的正弦值
     float yb = leg->LofBig * arm_sin_f32(leg->s2);

    // 计算 A 为 xb 减去 xa
     float A =  xb - xa;
    // 计算 B 为 yb 减去 ya
     float B =  yb - ya;
    // 计算 A 的平方
     float A2 =  A * A;
    // 计算 B 的平方
     float B2 =  B * B;

    // 计算 AB 的平方（A2 + B2）
     float AB2 = ( A2 + B2);
    // 计算 C 为 AB 的平方除以 2 倍小臂长度
    float C = ( AB2) / (2 * leg->LofSmall);
    // 计算 C 的平方
    float C2 = C * C;
    // 计算 SQ，即对 AB2 减去 C2 开平方根
    float SQ;
    arm_sqrt_f32(AB2 - C2, &SQ);
    // 计算 M 为（B + SQ）除以（A + C）
    float M = (B + SQ) / (A + C);
    // 计算 N 为（B + SQ）除以（A - C）
    float N = (B + SQ) / (A - C);

    // 将 2 倍反正切 M 的值赋值给 leg 的 s3
    leg->s3 = 2 * atan(M);
    // 将 2 倍反正切 N 的值赋值给 leg 的 s4
    leg->s4 = 2 * atan(N);
    // 计算 x 为 xa 加上小臂长度乘以 s3 的余弦值
    leg->x = xa + arm_cos_f32(leg->s3) * leg->LofSmall;
    // 计算 y 为 ya 加上小臂长度乘以 s3 的正弦值
    leg->y = ya + arm_sin_f32(leg->s3) * leg->LofSmall;

    // 计算 leg 的长度，即对（leg 的 x 减去轮轴 x0）的平方与（leg 的 y 减去轮轴 y0）的平方的和开平方根
    arm_sqrt_f32((leg->x - WheelX0) * (leg->x - WheelX0) + leg->y  * leg->y , &(leg->Len));
    // 计算 leg 的角度为半圆周减去（通过反正切计算得到的角度）
    leg->Angle = HalfOfPi - ((float)(atan2(leg->y , leg->x - WheelX0)));
    // 计算 leg 的正弦值
    leg->sina = arm_sin_f32(leg->Angle);
    // 计算 leg 的余弦值
    leg->cosa = arm_cos_f32(leg->Angle);
    // 计算 leg 的长度速度为 vx 乘以 leg 的正弦值加上 vy 乘以 leg 的余弦值
    leg->VofLen = leg->vx * leg->sina + leg->vy * leg->cosa;
    // 计算 leg 的角度速度为（vx 乘以 leg 的余弦值加上 vy 乘以 leg 的正弦值）除以 leg 的长度
    leg->WofAngle = (leg->vx * leg->cosa + leg->vy * leg->sina) / leg->Len;
}


/*雅可比转换*/
void Jacobian(float Fx, float Fy, LEGData_t* leg)
{
    float sin_3 = arm_sin_f32(leg->s3);
    float sin_4 = arm_sin_f32(leg->s4);
    float cos_3 = arm_cos_f32(leg->s3);
    float cos_4 = arm_cos_f32(leg->s4);
    float sin_1_3 = arm_sin_f32(leg->s1 - leg->s3);
    float sin_2_4 = arm_sin_f32(leg->s2 - leg->s4);
    float sin_3_4 = arm_sin_f32(leg->s3 - leg->s4);

    float l1 = (leg->LofBig);
    float l2 = (leg->LofBig);

    float w1 = (leg->motor_1->speed*0.01745f)/9.0f;
    float w2 = (leg->motor_2->speed*0.01745f)/9.0f;

    //期望关节力矩<--期望足端力
    leg->VData.vecX = l1 * 0.01f * (sin_1_3) * (Fy * cos_4 - Fx * sin_4) / (-sin_3_4);
    leg->VData.vecY = l2 * 0.01f * (sin_2_4) * (Fy * cos_3 - Fx * sin_3) / (sin_3_4);

    //速度雅可比，足端速度<--实测关节转速
    leg->vx = (-l2 * w2 * sin_3 * sin_2_4 + l1 * w1 * sin_4 * sin_1_3) / sin_3_4;
    leg->vy = (-l1 * w1 * cos_4 * sin_1_3 + l2 * w2 * cos_3 * sin_2_4) / sin_3_4;

}



float LQRLegCalc(LegAllDate_t* LQRLeg, BodyData_t* LQRBody)
{

    float x = (0 - LQRBody->klm_angle_w ) * LqrMatK[6]//轮位移
               +(0 - LQRBody->klm_speed_wl ) * LqrMatK[7]//轮速度
               +(0 - LQRBody->uprightRodAngle)  * LqrMatK[8]//摆杆竖直角度
              + (0 - LQRBody->uprightRodAngularSpeed) * LqrMatK[9]//摆杆竖直角速度
              + (0 - LQRBody->bodyTiltAngle)  * LqrMatK[10]//机体倾斜角度
              + (0 - LQRBody->bodyTiltAngularSpeed) * LqrMatK[11];//机体倾斜角速度

    return x * MatKLeg;
}




float LQRWheelCalc(chassis_move_t* LQRChassis, BodyData_t* LQRBody) 
{

    float x = 
					(0- LQRBody->klm_angle_w) * LqrMatK[0]
        + (0 - LQRBody->klm_speed_wl ) * LqrMatK[1]
        + (0 - LQRBody->uprightRodAngle)  * LqrMatK[2]
        + (0 - LQRBody->uprightRodAngularSpeed) * LqrMatK[3]
        + (0 - LQRBody->bodyTiltAngularSpeed) * LqrMatK[5];

    return x * MatKWheel;
} 
