#ifndef KF_H
#define KF_H
#include "cmsis_os.h"

#include "stm32f407xx.h"
// #include "user_lib.h"

// #include "mydwt.h"
#include "arm_math.h"
#include "math.h"
#include "stdint.h"
#include "stdlib.h"

#ifndef user_malloc
#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif
#endif

#define mat arm_matrix_instance_f32
#define Matrix_Init arm_mat_init_f32
#define Matrix_Add arm_mat_add_f32
#define Matrix_Subtract arm_mat_sub_f32
#define Matrix_Multiply arm_mat_mult_f32
#define Matrix_Transpose arm_mat_trans_f32
#define Matrix_Inverse arm_mat_inverse_f32

typedef struct kf_t
{
	int SkipEq1,SkipEq2,SkipEq3,SkipEq4,SkipEq5;
	
	int MatStatus;
	
    float *FilteredValue;//融合数据传递数据作用
    float *MeasuredVector;//传递量测
    float *ControlVector;//u传递

    uint8_t *MeasurementMap;      // 量测与状态的关系 how measurement relates to the state
    float *MeasurementDegree;     // 测量值对应H矩阵元素值 elements of each measurement in H
    float *MatR_DiagonalElements; // 量测方差 variance for each measurement
    float *StateMinVariance;      // 最小方差 避免方差过度收敛 suppress filter excessive convergence
    uint8_t *temp;

    uint8_t UseAutoAdjustment;
    uint8_t MeasurementValidNum;
	
	uint8_t xhatsize;//先(后)验状态估计值尺寸
	uint8_t usize;//控制变量尺寸
	uint8_t zsize;//实际观测值尺寸大小
	
	mat xhat;//先验状态估计值
	mat xhatposter;//The posterior state estimate后验状态估计值
	mat u;
	mat z;
	mat P;//先验估计协方差
	mat Pposter;//后验估计协方差
	mat F,FT;//状态转移矩阵
	mat B;//控制矩阵
	mat H,HT;//测量矩阵,把状态变量转化为预测观测值	HT为H转置
	mat Q;//过程噪声协方差
	mat R;//测量噪声协方差
	mat K;//k gain
	mat S, temp_matrix, temp_matrix1, temp_vector, temp_vector1;
    mat M;
	
	float *xhat_data, *xhatposter_data;
    float *u_data;
    float *z_data;
    float *P_data, *Pposter_data;
    float *F_data, *FT_data;
    float *B_data;
    float *H_data, *HT_data;
    float *Q_data;
    float *R_data;
    float *K_data;
	float *S_data, *temp_matrix_data, *temp_matrix_data1, *temp_vector_data, *temp_vector_data1;//过渡
    float *M_data;

	// 用户定义函数,可以替换或扩展基准KF的功能
    void (*User_Func0_f)(struct kf_t *kf);
    void (*User_Func1_f)(struct kf_t *kf);
    void (*User_Func2_f)(struct kf_t *kf);
    void (*User_Func3_f)(struct kf_t *kf);
    void (*User_Func4_f)(struct kf_t *kf);
    void (*User_Func5_f)(struct kf_t *kf);
    void (*User_Func6_f)(struct kf_t *kf);

}kF_t;

void KF_Init(kF_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize);
void Kalman_Filter_Measure(kF_t *kf);
void Kalman_Filter_xhatMinusUpdate(kF_t *kf);
void Kalman_Filter_PminusUpdate(kF_t *kf);
void Kalman_Filter_SetK(kF_t *kf);
void Kalman_Filter_xhatUpdate(kF_t *kf);
void Kalman_Filter_P_Update(kF_t *kf);
float *Kalman_Filter_Update(kF_t *kf);


#endif
