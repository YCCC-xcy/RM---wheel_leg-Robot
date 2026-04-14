#ifndef __RLS_H
#define __RLS_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * RLS (递归最小二乘) 模块
 * 用途: 在线辨识电机功率模型参数 k1, k2
 * 
 * 功率模型: P = τΩ + k1|Ω| + k2·τ² + k3
 * RLS辨识目标: k1, k2 (2维)
 * 样本向量: [|Ω|, τ²]
 * 实际输出: P_measured - τΩ - k3
 * ================================================================ */

/* ----------------------------------------------------------------
 * 宏开关: 是否启用RLS自适应辨识
 * 默认关闭, 使用固定k1/k2参数
 * 要开启时将此宏改为 1
 * ---------------------------------------------------------------- */
#define RLS_ENABLE  0   /* 0=关闭(使用固定参数), 1=开启(在线辨识) */

/* RLS 2维结构体 (对应辨识 k1, k2) */
typedef struct
{
    /* --- 参数向量 --- */
    float k1;       /* |Ω| 项系数, 对应转速损耗  */
    float k2;       /* τ² 项系数, 对应铜损      */

    /* --- RLS内部矩阵 (2x2) 行优先存储 --- */
    float P[2][2];  /* 协方差矩阵 (Transfer Matrix) */
    float K[2];     /* 增益向量                    */

    /* --- 算法参数 --- */
    float lambda;   /* 遗忘因子, 推荐 0.9999        */
    float delta;    /* 协方差矩阵初始值 (非奇异)    */

    /* --- 统计信息 --- */
    uint32_t update_cnt;    /* 更新次数计数 */
    uint8_t  is_enabled;    /* 运行时开关: 1=启用, 0=暂停 */

} RLS_t;

/* ----------------------------------------------------------------
 * 函数声明
 * ---------------------------------------------------------------- */

/**
 * @brief  初始化RLS模块
 * @param  rls      RLS结构体指针
 * @param  delta    协方差矩阵初始值 (推荐: 1e-5 ~ 1e3, 越大收敛越快但越不稳)
 * @param  lambda   遗忘因子 (推荐: 0.9999, 越小对变化响应越快但越不稳)
 * @param  k1_init  k1初始值 (推荐先用离线辨识值)
 * @param  k2_init  k2初始值 (推荐先用离线辨识值)
 */
void RLS_Init(RLS_t *rls, float delta, float lambda, float k1_init, float k2_init);

/**
 * @brief  重置RLS模块 (保留参数, 重置协方差矩阵)
 */
void RLS_Reset(RLS_t *rls);

/**
 * @brief  RLS单步更新
 * @param  rls          RLS结构体指针
 * @param  omega_abs    电机角速度绝对值 |Ω| (rad/s)
 * @param  torque_sq    电机力矩平方 τ² (N²·m²)
 * @param  actual_loss  实测功率损耗 = P_measured - τΩ - k3 (W)
 * @note   只有 rls->is_enabled==1 且 RLS_ENABLE==1 时才更新
 */
void RLS_Update(RLS_t *rls, float omega_abs, float torque_sq, float actual_loss);

/**
 * @brief  运行时启用/禁用RLS更新
 * @param  rls      RLS结构体指针
 * @param  enable   1=启用, 0=禁用
 */
void RLS_SetEnable(RLS_t *rls, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __RLS_H */