#ifndef __KALMAN_FILTER_H
#define __KALMAN_FILTER_H
#include "cmsis_os.h"

//#include "stm32f407xx.h"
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
	
    float *FilteredValue;//�ں����ݴ�����������
    float *MeasuredVector;//��������
    float *ControlVector;//u����

    uint8_t *MeasurementMap;      // ������״̬�Ĺ�ϵ how measurement relates to the state
    float *MeasurementDegree;     // ����ֵ��ӦH����Ԫ��ֵ elements of each measurement in H
    float *MatR_DiagonalElements; // ���ⷽ�� variance for each measurement
    float *StateMinVariance;      // ��С���� ���ⷽ��������� suppress filter excessive convergence
    uint8_t *temp;

    uint8_t UseAutoAdjustment;
    uint8_t MeasurementValidNum;
	
	uint8_t xhatsize;//��(��)��״̬����ֵ�ߴ�
	uint8_t usize;//���Ʊ����ߴ�
	uint8_t zsize;//ʵ�ʹ۲�ֵ�ߴ��С
	
	mat xhat;//����״̬����ֵ
	mat xhatposter;//The posterior state estimate����״̬����ֵ
	mat u;
	mat z;
	mat P;//�������Э����
	mat Pposter;//�������Э����
	mat F,FT;//״̬ת�ƾ���
	mat B;//���ƾ���
	mat H,HT;//��������,��״̬����ת��ΪԤ��۲�ֵ	HTΪHת��
	mat Q;//��������Э����
	mat R;//��������Э����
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
	float *S_data, *temp_matrix_data, *temp_matrix_data1, *temp_vector_data, *temp_vector_data1;//����
    float *M_data;

	// �û����庯��,�����滻����չ��׼KF�Ĺ���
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
