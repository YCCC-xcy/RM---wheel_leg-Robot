#include "rls.h"
#include <string.h>
#include <math.h>

/* ================================================================
 * 内部辅助: 2x2矩阵运算 (内联, 不对外暴露)
 * ================================================================ */

/* res = A * b, A[2][2], b[2], res[2] */
static inline void mat2x2_mul_vec2(const float A[2][2], const float b[2], float res[2])
{
    res[0] = A[0][0] * b[0] + A[0][1] * b[1];
    res[1] = A[1][0] * b[0] + A[1][1] * b[1];
}

/* scalar = a^T * b, a[2], b[2] */
static inline float vec2_dot(const float a[2], const float b[2])
{
    return a[0] * b[0] + a[1] * b[1];
}

/* res = A - K * phi^T * A, 用于协方差更新 */
/* 即: P_new = (P - K * phi^T * P) / lambda */
static inline void update_covariance(float P[2][2], const float K[2], const float phi[2], float lambda)
{
    /* temp = phi^T * P => 1x2 向量 */
    float temp[2];
    temp[0] = phi[0] * P[0][0] + phi[1] * P[1][0];
    temp[1] = phi[0] * P[0][1] + phi[1] * P[1][1];

    /* K_outer = K * temp => 2x2 矩阵 */
    float K_outer[2][2];
    K_outer[0][0] = K[0] * temp[0];
    K_outer[0][1] = K[0] * temp[1];
    K_outer[1][0] = K[1] * temp[0];
    K_outer[1][1] = K[1] * temp[1];

    /* P = (P - K_outer) / lambda */
    P[0][0] = (P[0][0] - K_outer[0][0]) / lambda;
    P[0][1] = (P[0][1] - K_outer[0][1]) / lambda;
    P[1][0] = (P[1][0] - K_outer[1][0]) / lambda;
    P[1][1] = (P[1][1] - K_outer[1][1]) / lambda;
}

/* ================================================================
 * 公开函数实现
 * ================================================================ */

void RLS_Init(RLS_t *rls, float delta, float lambda, float k1_init, float k2_init)
{
    if (rls == NULL) return;

    rls->k1     = k1_init;
    rls->k2     = k2_init;
    rls->lambda = lambda;
    rls->delta  = delta;
    rls->update_cnt = 0;
    rls->is_enabled = 0; /* 默认禁用, 需要显式启用 */

    /* 初始化协方差矩阵为 delta * I */
    rls->P[0][0] = delta;  rls->P[0][1] = 0.0f;
    rls->P[1][0] = 0.0f;   rls->P[1][1] = delta;

    rls->K[0] = 0.0f;
    rls->K[1] = 0.0f;
}

void RLS_Reset(RLS_t *rls)
{
    if (rls == NULL) return;

    /* 只重置协方差矩阵和增益, 保留已辨识的k1/k2参数 */
    rls->P[0][0] = rls->delta;  rls->P[0][1] = 0.0f;
    rls->P[1][0] = 0.0f;        rls->P[1][1] = rls->delta;
    rls->K[0]    = 0.0f;
    rls->K[1]    = 0.0f;
    rls->update_cnt = 0;
}

void RLS_Update(RLS_t *rls, float omega_abs, float torque_sq, float actual_loss)
{
    if (rls == NULL) return;

/* 编译期开关: RLS_ENABLE=0 时整个函数体被编译器忽略 */
#if RLS_ENABLE
    /* 运行时开关 */
    if (!rls->is_enabled) return;

    /* 死区保护: 样本太小时不更新, 防止协方差矩阵发散 */
    if (fabsf(actual_loss) < 1.0f) return;

    /* 样本向量 phi = [|Ω|, τ²]^T */
    float phi[2] = { omega_abs, torque_sq };

    /* 增益计算: K = P * phi / (lambda + phi^T * P * phi) */
    float Pphi[2];
    mat2x2_mul_vec2(rls->P, phi, Pphi);

    float denom = rls->lambda + vec2_dot(phi, Pphi);

    /* 防止除零 */
    if (fabsf(denom) < 1e-10f) return;

    rls->K[0] = Pphi[0] / denom;
    rls->K[1] = Pphi[1] / denom;

    /* 参数更新: theta = theta + K * (y - phi^T * theta) */
    float y_hat      = phi[0] * rls->k1 + phi[1] * rls->k2;  /* 预测损耗 */
    float innovation = actual_loss - y_hat;                    /* 残差      */

    rls->k1 += rls->K[0] * innovation;
    rls->k2 += rls->K[1] * innovation;

    /* 参数有效性保护: k1, k2 不能为负数 */
    if (rls->k1 < 1e-5f) rls->k1 = 1e-5f;
    if (rls->k2 < 1e-5f) rls->k2 = 1e-5f;

    /* 协方差矩阵更新 */
    update_covariance(rls->P, rls->K, phi, rls->lambda);

    rls->update_cnt++;

#else
    /* RLS_ENABLE=0: 什么都不做, 使用Init时传入的固定参数 */
    (void)rls;
    (void)omega_abs;
    (void)torque_sq;
    (void)actual_loss;
#endif /* RLS_ENABLE */
}

void RLS_SetEnable(RLS_t *rls, uint8_t enable)
{
    if (rls == NULL) return;
    rls->is_enabled = enable ? 1u : 0u;
}