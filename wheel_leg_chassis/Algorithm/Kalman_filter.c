#include "Kalman_filter.h"
#include "main.h"
#include "user_lib.h"
#include "arm_math.h"

uint16_t sizeof_fp32, sizeof_fp64;

#define mat arm_matrix_instance_f32
#define Matrix_Init arm_mat_init_f32
#define Matrix_Add arm_mat_add_f32
#define Matrix_Subtract arm_mat_sub_f32
#define Matrix_Multiply arm_mat_mult_f32
#define Matrix_Transpose arm_mat_trans_f32
#define Matrix_Inverse arm_mat_inverse_f32

static void H_K_R_Adjustment(kF_t *kf);

/// @brief KF�ṹ���ʼ��
/// @param kf 
/// @param xhatsize 
/// @param usize 
/// @param zsize 
void KF_Init(kF_t *kf, uint8_t xhatsize, uint8_t usize, uint8_t zsize)
{
    sizeof_fp32 = sizeof(fp32);
    sizeof_fp64 = sizeof(fp64);

    kf->xhatsize = xhatsize;
    kf->usize = usize;
    kf->zsize = zsize;

    kf->MeasurementValidNum = 0;
//    kf->UseAutoAdjustment = 1; // �����Զ�����H,R,Z����

    kf->MeasurementMap = (uint8_t *)user_malloc(sizeof(uint8_t) * zsize);
    memset(kf->MeasurementMap, 0, sizeof(uint8_t) * zsize);

    kf->MeasurementDegree = (fp32 *)user_malloc(sizeof_fp32 * zsize);
    memset(kf->MeasurementDegree, 0, sizeof_fp32 * zsize); // �����ڲ�ȫ����0

    kf->MatR_DiagonalElements = (fp32 *)user_malloc(sizeof_fp32 * zsize);
    memset(kf->MatR_DiagonalElements, 0, sizeof_fp32 * zsize);

    kf->StateMinVariance = (fp32 *)user_malloc(sizeof_fp32 * xhatsize);
    memset(kf->StateMinVariance, 0, sizeof_fp32 * xhatsize);

    kf->temp = (uint8_t *)user_malloc(sizeof(uint8_t) * zsize);
    memset(kf->temp, 0, sizeof(uint8_t) * zsize);

    kf->FilteredValue = (fp32 *)user_malloc(sizeof_fp32 * xhatsize);
    memset(kf->FilteredValue, 0, sizeof_fp32 * xhatsize);
    kf->MeasuredVector = (fp32 *)user_malloc(sizeof_fp32 * zsize);
    memset(kf->MeasuredVector, 0, sizeof_fp32 * zsize);
    kf->ControlVector = (fp32 *)user_malloc(sizeof_fp32 * usize);
    memset(kf->ControlVector, 0, sizeof_fp32 * usize);

    kf->xhat_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize);
    memset(kf->xhat_data, 0, sizeof_fp32 * xhatsize);
    Matrix_Init(&kf->xhat, kf->xhatsize, 1, (fp32 *)kf->xhat_data);

    kf->xhatposter_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize);
    memset(kf->xhatposter_data, 0, sizeof_fp32 * xhatsize);
    Matrix_Init(&kf->xhatposter, kf->xhatsize, 1, (fp32 *)kf->xhatposter_data);

    if (usize != 0)
    {
        kf->u_data = (fp32 *)user_malloc(sizeof_fp32 * usize);
        memset(kf->u_data, 0, sizeof_fp32 * usize);
        Matrix_Init(&kf->u, kf->usize, 1, (fp32 *)kf->u_data);
    }

    kf->z_data = (fp32 *)user_malloc(sizeof_fp32 * zsize);
    memset(kf->z_data, 0, sizeof_fp32 * zsize);
    Matrix_Init(&kf->z, kf->zsize, 1, (fp32 *)kf->z_data);

    kf->P_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * xhatsize);
    memset(kf->P_data, 0, sizeof_fp32 * xhatsize * xhatsize);
    Matrix_Init(&kf->P, kf->xhatsize, kf->xhatsize, (fp32 *)kf->P_data);

    kf->Pposter_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * xhatsize);
    memset(kf->Pposter_data, 0, sizeof_fp32 * xhatsize * xhatsize);
    Matrix_Init(&kf->Pposter, kf->xhatsize, kf->xhatsize, (fp32 *)kf->Pposter_data);

    kf->F_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * xhatsize);
    memset(kf->F_data, 0, sizeof_fp32 * xhatsize * xhatsize);
    Matrix_Init(&kf->F, kf->xhatsize, kf->xhatsize, (fp32 *)kf->F_data);

    kf->FT_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * xhatsize);
    memset(kf->FT_data, 0, sizeof_fp32 * xhatsize * xhatsize);
    Matrix_Init(&kf->FT, kf->xhatsize, kf->xhatsize, (fp32 *)kf->FT_data);

    if (usize != 0)
    {
        kf->B_data = (fp32 *)user_malloc(sizeof_fp32 * usize * xhatsize);
        memset(kf->B_data, 0, sizeof_fp32 * usize * xhatsize);
        Matrix_Init(&kf->B, kf->xhatsize, kf->usize, (fp32 *)kf->B_data);
    }

    kf->H_data = (fp32 *)user_malloc(sizeof_fp32 * zsize * xhatsize);
    kf->HT_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * zsize);
    memset(kf->H_data, 0, sizeof_fp32 * zsize * xhatsize);
    memset(kf->HT_data, 0, sizeof_fp32 * xhatsize * zsize);
    Matrix_Init(&kf->H, kf->zsize, kf->xhatsize, (fp32 *)kf->H_data);
    Matrix_Init(&kf->HT, kf->xhatsize, kf->zsize, (fp32 *)kf->HT_data);

    kf->Q_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * xhatsize);
    memset(kf->Q_data, 0, sizeof_fp32 * xhatsize * xhatsize);
    Matrix_Init(&kf->Q, kf->xhatsize, kf->xhatsize, (fp32 *)kf->Q_data);

    kf->R_data = (fp32 *)user_malloc(sizeof_fp32 * zsize * zsize);
    memset(kf->R_data, 0, sizeof_fp32 * zsize * zsize);
    Matrix_Init(&kf->R, kf->zsize, kf->zsize, (fp32 *)kf->R_data);

    kf->K_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * zsize);
    memset(kf->K_data, 0, sizeof_fp32 * xhatsize * zsize);
    Matrix_Init(&kf->K, kf->xhatsize, kf->zsize, (fp32 *)kf->K_data);

    kf->S_data = (fp32 *)user_malloc(sizeof_fp32 * kf->xhatsize * kf->xhatsize);
    kf->temp_matrix_data = (fp32 *)user_malloc(sizeof_fp32 * kf->xhatsize * kf->xhatsize);
    kf->temp_matrix_data1 = (fp32 *)user_malloc(sizeof_fp32 * kf->xhatsize * kf->xhatsize);
    kf->temp_vector_data = (fp32 *)user_malloc(sizeof_fp32 * kf->xhatsize);
    kf->temp_vector_data1 = (fp32 *)user_malloc(sizeof_fp32 * kf->xhatsize);
    Matrix_Init(&kf->S, kf->xhatsize, kf->xhatsize, (fp32 *)kf->S_data);
    Matrix_Init(&kf->temp_matrix, kf->xhatsize, kf->xhatsize, (fp32 *)kf->temp_matrix_data);
    Matrix_Init(&kf->temp_matrix1, kf->xhatsize, kf->xhatsize, (fp32 *)kf->temp_matrix_data1);
    Matrix_Init(&kf->temp_vector, kf->xhatsize, 1, (fp32 *)kf->temp_vector_data);
    Matrix_Init(&kf->temp_vector1, kf->xhatsize, 1, (fp32 *)kf->temp_vector_data1);

    kf->M_data = (fp32 *)user_malloc(sizeof_fp32 * xhatsize * xhatsize);
    memset(kf->M_data, 0, sizeof_fp32 * xhatsize * xhatsize);
    Matrix_Init(&kf->M, kf->xhatsize, kf->xhatsize, (fp32 *)kf->M_data);

    kf->SkipEq1 = 0;
    kf->SkipEq2 = 0;
    kf->SkipEq3 = 0;
    kf->SkipEq4 = 0;
    kf->SkipEq5 = 0;
}

/// @brief ��ò�����Ϣ
/// @param kf 
void Kalman_Filter_Mersure(kF_t *kf)
{
    // ����H K R������������Զ�����
    if (kf->UseAutoAdjustment != 0)
        H_K_R_Adjustment(kf);
    else
    {
        memcpy(kf->z_data, kf->MeasuredVector, sizeof_fp32 * kf->zsize);
        memset(kf->MeasuredVector, 0, sizeof_fp32 * kf->zsize);
    }

    memcpy(kf->u_data, kf->ControlVector, sizeof_fp32 * kf->usize);
}

// �������1. xhat'(k)= A��xhat(k-1) + B��u
void Kalman_Filter_xhatMinusUpdate(kF_t *kf)
{
    if (!kf->SkipEq1)
    {
        if (kf->usize > 0)
        {
            kf->temp_vector.numRows = kf->xhatsize;
            kf->temp_vector.numCols = 1;
            kf->MatStatus = Matrix_Multiply(&kf->F, &kf->xhat, &kf->temp_vector);
            kf->temp_vector1.numRows = kf->xhatsize;
            kf->temp_vector1.numCols = 1;
            kf->MatStatus = Matrix_Multiply(&kf->B, &kf->u, &kf->temp_vector1);
            kf->MatStatus = Matrix_Add(&kf->temp_vector, &kf->temp_vector1, &kf->xhatposter);
        }
        else
        {
            kf->MatStatus = arm_mat_mult_f32(&kf->F, &kf->xhat, &kf->xhatposter);
        }
    }
}

/// @brief Ԥ�����2. P'(k) =  A��P(k-1)��AT + Q
/// @param kf 
void Kalman_Filter_PminusUpdate(kF_t *kf)
{
    if (!kf->SkipEq2)
    {
        kf->MatStatus = Matrix_Transpose(&kf->F, &kf->FT);
        kf->MatStatus = Matrix_Multiply(&kf->F, &kf->P, &kf->Pposter);
        kf->temp_matrix.numRows = kf->Pposter.numRows;
        kf->temp_matrix.numCols = kf->FT.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->Pposter, &kf->FT, &kf->temp_matrix); // temp_matrix = F P(k-1) FT
        kf->MatStatus = Matrix_Add(&kf->temp_matrix, &kf->Q, &kf->Pposter);
    }
}

// �������3. K(k) = P'(k)��HT / (H��P'(k)��HT + R)
void Kalman_Filter_SetK(kF_t *kf)
{
    if (!kf->SkipEq3)
    {
        kf->MatStatus = Matrix_Transpose(&kf->H, &kf->HT); // z|x => x|z
        kf->temp_matrix.numRows = kf->H.numRows;
        kf->temp_matrix.numCols = kf->Pposter.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->H, &kf->Pposter, &kf->temp_matrix); // temp_matrix = H��P'(k)
        kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
        kf->temp_matrix1.numCols = kf->HT.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->HT, &kf->temp_matrix1); // temp_matrix1 = H��P'(k)��HT
        kf->S.numRows = kf->R.numRows;
        kf->S.numCols = kf->R.numCols;
        kf->MatStatus = Matrix_Add(&kf->temp_matrix1, &kf->R, &kf->S); // S = H P'(k) HT + R
        kf->MatStatus = Matrix_Inverse(&kf->S, &kf->temp_matrix1);     // temp_matrix1 = inv(H��P'(k)��HT + R)
        kf->temp_matrix.numRows = kf->Pposter.numRows;
        kf->temp_matrix.numCols = kf->HT.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->Pposter, &kf->HT, &kf->temp_matrix); // temp_matrix = P'(k)��HT
        kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);
    }
}

/// @brief �ں�4. xhat(k) = xhat'(k) + K(k)��(z(k) - H��xhat'(k))
/// @param kf 
void Kalman_Filter_xhatUpdate(kF_t *kf)
{
    if (!kf->SkipEq4)
    {
        kf->temp_vector.numRows = kf->H.numRows;
        kf->temp_vector.numCols = 1;
        kf->MatStatus = Matrix_Multiply(&kf->H, &kf->xhatposter, &kf->temp_vector); // temp_vector = H xhat'(k)
        kf->temp_vector1.numRows = kf->z.numRows;
        kf->temp_vector1.numCols = 1;
        kf->MatStatus = Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1); // temp_vector1 = z(k) - H��xhat'(k)
        kf->temp_vector.numRows = kf->K.numRows;
        kf->temp_vector.numCols = 1;
        kf->MatStatus = Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector); // temp_vector = K(k)��(z(k) - H��xhat'(k))
        // kf->MatStatus = Matrix_Multiply(&kf->M, &&kf->temp_vector, )
        kf->MatStatus = Matrix_Add(&kf->xhatposter, &kf->temp_vector, &kf->xhat);
    }
}

// ��������5. P(k) = (1-K(k)��H)��P'(k) ==> P(k) = P'(k)-K(k)��H��P'(k)
void Kalman_Filter_P_Update(kF_t *kf)
{
    if (!kf->SkipEq5)
    {
        kf->temp_matrix.numRows = kf->K.numRows;
        kf->temp_matrix.numCols = kf->H.numCols;
        kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
        kf->temp_matrix1.numCols = kf->Pposter.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->K, &kf->H, &kf->temp_matrix);                  // temp_matrix = K(k)��H
        kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->Pposter, &kf->temp_matrix1); // temp_matrix1 = K(k)��H��P'(k)
        kf->MatStatus = Matrix_Subtract(&kf->Pposter, &kf->temp_matrix1, &kf->P);
    }
}


/// @brief 
/// @param kf 
/// @return 
fp32 *Kalman_Filter_Update(kF_t *kf)
{
    // ���������Ϣ
    Kalman_Filter_Mersure(kf);
    if (kf->User_Func0_f != NULL)
        kf->User_Func0_f(kf);

    // xhat'(k)= A��xhat(k-1) + B��u
    Kalman_Filter_xhatMinusUpdate(kf);
    if (kf->User_Func1_f != NULL)
        kf->User_Func1_f(kf);

    // P'(k) = A��P(k-1)��AT + Q
    Kalman_Filter_PminusUpdate(kf);
    if (kf->User_Func2_f != NULL)
        kf->User_Func2_f(kf);

    if (kf->MeasurementValidNum != 0 || kf->UseAutoAdjustment == 0)
    {
        // K(k) = P'(k)��HT / (H��P'(k)��HT + R)
        Kalman_Filter_SetK(kf);
        if (kf->User_Func3_f != NULL)
            kf->User_Func3_f(kf);

        // xhat(k) = xhat'(k) + K(k)��(z(k) - H��xhat'(k))
        Kalman_Filter_xhatUpdate(kf);
        if (kf->User_Func4_f != NULL)
            kf->User_Func4_f(kf);

        // P(k) = (1-K(k)��H)��P'(k) ==> P(k) = P'(k)-K(k)��H��P'(k)
        Kalman_Filter_P_Update(kf);
    }
    else
    {
        memcpy(kf->xhat_data, kf->xhatposter_data, sizeof_fp32 * kf->xhatsize);
        memcpy(kf->P_data, kf->Pposter_data, sizeof_fp32 * kf->xhatsize * kf->xhatsize);
    }

    if (kf->User_Func5_f != NULL)
        kf->User_Func5_f(kf);

    for (uint8_t i = 0; i < kf->xhatsize; i++)
    {
        if (kf->P_data[i * kf->xhatsize + i] < kf->StateMinVariance[i])
            kf->P_data[i * kf->xhatsize + i] = kf->StateMinVariance[i];
    }

    memcpy(kf->FilteredValue, kf->xhat_data, sizeof_fp32 * kf->xhatsize);

    if (kf->User_Func6_f != NULL)
        kf->User_Func6_f(kf);

    return kf->FilteredValue;
}

static void H_K_R_Adjustment(kF_t *kf)
{
    kf->MeasurementValidNum = 0;

    memcpy(kf->z_data, kf->MeasuredVector, sizeof_fp32 * kf->zsize);
    memset(kf->MeasuredVector, 0, sizeof_fp32 * kf->zsize);

    // ʶ������������Ч�Բ���������H R K
    memset(kf->R_data, 0, sizeof_fp32 * kf->zsize * kf->zsize);
    memset(kf->H_data, 0, sizeof_fp32 * kf->xhatsize * kf->zsize);
    for (uint8_t i = 0; i < kf->zsize; i++)
    {
        // ��������Ч����
        if (kf->z_data[i] != 0)
        {
            // �ع�����z
            // rebuild vector z
            kf->z_data[kf->MeasurementValidNum] = kf->z_data[i];
            kf->temp[kf->MeasurementValidNum] = i;
            // �ع�����H
            // rebuild matrix H
            kf->H_data[kf->xhatsize * kf->MeasurementValidNum + kf->MeasurementMap[i] - 1] = kf->MeasurementDegree[i];
            kf->MeasurementValidNum++;
        }
    }
    for (uint8_t i = 0; i < kf->MeasurementValidNum; i++)
    {
        // �ع�����R
        kf->R_data[i * kf->MeasurementValidNum + i] = kf->MatR_DiagonalElements[kf->temp[i]];
    }

    // ��������ά��
    kf->H.numRows = kf->MeasurementValidNum;
    kf->H.numCols = kf->xhatsize;
    kf->HT.numRows = kf->xhatsize;
    kf->HT.numCols = kf->MeasurementValidNum;
    kf->R.numRows = kf->MeasurementValidNum;
    kf->R.numCols = kf->MeasurementValidNum;
    kf->K.numRows = kf->xhatsize;
    kf->K.numCols = kf->MeasurementValidNum;
    kf->z.numRows = kf->MeasurementValidNum;
}
