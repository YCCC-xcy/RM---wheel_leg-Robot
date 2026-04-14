#ifndef __POWER_CTRL_H
#define __POWER_CTRL_H

#include "main.h"
#include "rls.h"
#include "dj_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * 功率控制模块
 * 适用: 轮腿机器人, 2个轮电机 (M3508)
 *
 * 功率模型: P_i = τ_i·Ω_i + k1|Ω_i| + k2·τ_i² + k3/n
 * 总功率:   P   = ΣP_i
 *
 * 开关说明:
 *   POWER_CTRL_ENABLE     = 0: 功率环关闭, 直接透传PID输出
 *   POWER_CTRL_ENABLE     = 1: 启用功率环限制
 *   ENERGY_LOOP_ENABLE    = 0: 能量环关闭 (无裁判系统时默认关闭)
 *   ENERGY_LOOP_ENABLE    = 1: 启用能量环 (需要裁判系统反馈)
 * ================================================================ */

/* ----------------------------------------------------------------
 * 编译期开关
 * ---------------------------------------------------------------- */
#define POWER_CTRL_ENABLE       0   /* 0=关闭功率环, 1=启用功率环     */
#define ENERGY_LOOP_ENABLE      0   /* 0=关闭能量环, 1=启用能量环     */

/* ----------------------------------------------------------------
 * 电机参数 (M3508 + C620电调)
 * ---------------------------------------------------------------- */
/* M3508等效力矩常数 (已含减速比):
 * KA_motor = 0.3 N·m/A  (电机本体)
 * 等效到输出轴: KA_output = KA_motor × gear_ratio = 0.3 × 14 = 4.2 N·m/A
 * 但功率计算用的是输出轴力矩和输出轴角速度, P = τ_output × Ω_output
 * τ_output = I × KA_output = I × 4.2
 * 所以 MOTOR_KA 填 4.2f
 * 如果改减速比: MOTOR_KA = 0.3f × 新减速比
 */
#define MOTOR_KA                0.3f        /* N·m/A, M3508输出轴等效值 (0.3 × 14) */
/* C620电调输出范围: [-16384, 16384] 对应 [-20A, 20A] */
#define MOTOR_OUTPUT_TO_AMP     (20.0f / 16384.0f)  /* 输出值→电流 系数 */
/* 力矩转换系数: 输出值 → 力矩(N·m) */
#define OUTPUT_TO_TORQUE        (MOTOR_OUTPUT_TO_AMP * MOTOR_KA)
/* 力矩 → 输出值 */
#define TORQUE_TO_OUTPUT        (1.0f / OUTPUT_TO_TORQUE)

/* ----------------------------------------------------------------
 * 功率模型参数 (固定值, RLS关闭时使用)
 * 可通过实验离线标定后填入
 * ---------------------------------------------------------------- */
#define POWER_K1_DEFAULT        0.22f   /* |Ω| 系数, 转速损耗         */
#define POWER_K2_DEFAULT        1.2f   /* τ² 系数, 铜损              */
#define POWER_K3_DEFAULT        2.40f   /* 系统静态损耗(W)            */


/* ----------------------------------------------------------------
 * 功率限制参数
 * ---------------------------------------------------------------- */
#define POWER_MAX_DEFAULT       80.0f   /* 默认最大功率上限 (W)        */
#define POWER_MIN_LIMIT         15.0f   /* 最小功率下限 (W), 防止过保守 */

/* 功率分配: 大P分配置信度阈值 */
#define ERROR_POWER_DIST_SET    10.0f   /* 误差大于此值, 100%大P分配   */
#define PROP_POWER_DIST_SET     3.0f    /* 误差小于此值, 100%等比分配  */

/* ----------------------------------------------------------------
 * 能量环参数 (ENERGY_LOOP_ENABLE=1 时生效)
 * ---------------------------------------------------------------- */
#define ENERGY_LOOP_KP          50.0f   /* 能量环P增益                 */
#define ENERGY_LOOP_KD          0.2f    /* 能量环D增益 (防超调)        */
/* 目标缓冲能量 (J), 裁判系统最大缓冲能量通常为60J */
#define ENERGY_TARGET_FULL      50.0f   /* 能量高于此值, 放开功率      */
#define ENERGY_TARGET_BASE      30.0f   /* 能量低于此值, 收紧功率      */

/* ----------------------------------------------------------------
 * 电机轮子数量 (你是2轮)
 * ---------------------------------------------------------------- */
#define POWER_MOTOR_NUM         2

/* ================================================================
 * 数据结构
 * ================================================================ */

/**
 * @brief 单电机功率控制对象
 * @note  对应C++版本的 PowerObj
 */
typedef struct
{
    float pid_output;       /* PID原始输出 (电调输出值, [-16384, 16384]) */
    float cur_av;           /* 当前角速度 Ω (rad/s)                     */
    float set_av;           /* 目标角速度 Ω_set (rad/s)                 */
    float pid_max_output;   /* PID最大输出限幅值                        */
} PowerObj_t;

/**
 * @brief 功率状态信息 (供调试观察)
 */
typedef struct
{
    float estimated_power;          /* 模型预测总功率 (W)            */
    float max_power_limited;        /* 当前实际功率上限 (W)          */
    float sum_power_cmd;            /* 限幅前指令总功率 (W)          */
    float effective_power;          /* 有效机械功率 τ·Ω 之和 (W)    */
    float power_loss;               /* 预测损耗功率 (W)              */
    float k1;                       /* 当前k1值 (可被RLS更新)        */
    float k2;                       /* 当前k2值 (可被RLS更新)        */
    float k3;                       /* 系统静态损耗 (W)              */
    float user_max_power;           /* 用户设定的功率上限 (W)        */

#if ENERGY_LOOP_ENABLE
    float energy_feedback;          /* 当前能量反馈值 (J)            */
    float energy_loop_output;       /* 能量环输出 (W)                */
#endif
} PowerStatus_t;

/**
 * @brief 功率控制器主结构体
 */
typedef struct
{
    /* --- 模型参数 (可被RLS更新) --- */
    float k1;
    float k2;
    float k3;

    /* --- 功率限制 --- */
    float user_max_power;       /* 用户配置的功率上限 (W)           */
    float base_max_power;       /* 能量环输出的功率下限 (W)         */
    float full_max_power;       /* 能量环输出的功率上限 (W)         */

    /* --- RLS模块 --- */
    RLS_t rls;

    /* --- 能量环状态 (ENERGY_LOOP_ENABLE=1 时使用) --- */
#if ENERGY_LOOP_ENABLE
    float energy_feedback;      /* 能量环反馈值 (来自裁判系统, J)   */
    float energy_error_last;    /* 上一次能量误差 (用于D项)         */
#endif

    /* --- 状态信息 --- */
    PowerStatus_t status;

    /* --- 初始化标志 --- */
    uint8_t is_initialized;

} PowerCtrl_t;

/* ================================================================
 * 函数声明
 * ================================================================ */

/**
 * @brief  功率控制器初始化
 * @param  ctrl         功率控制器指针
 * @param  max_power    初始功率上限 (W), 推荐80.0f
 * @param  k1           k1初始值, 推荐 POWER_K1_DEFAULT
 * @param  k2           k2初始值, 推荐 POWER_K2_DEFAULT
 * @param  k3           k3初始值, 推荐 POWER_K3_DEFAULT
 */
void PowerCtrl_Init(PowerCtrl_t *ctrl, float max_power, float k1, float k2, float k3);

/**
 * @brief  设置功率上限
 * @param  ctrl         功率控制器指针
 * @param  max_power    新的功率上限 (W)
 * @note   会被限制在 [POWER_MIN_LIMIT, 无穷大] 范围内
 */
void PowerCtrl_SetMaxPower(PowerCtrl_t *ctrl, float max_power);

/**
 * @brief  预测单电机功率
 * @param  ctrl         功率控制器指针
 * @param  torque       电机力矩 τ (N·m)
 * @param  omega        电机角速度 Ω (rad/s)
 * @param  n            总电机数量 (用于均摊k3/n)
 * @return 预测功率 (W)
 */
float PowerCtrl_EstimateSinglePower(const PowerCtrl_t *ctrl, float torque, float omega, int n);

/**
 * @brief  核心接口: 输入2路PID原始输出, 返回2路功率限制后输出
 * @param  ctrl         功率控制器指针
 * @param  objs         2个电机的PowerObj数组指针 (长度=POWER_MOTOR_NUM)
 * @param  output       输出数组 (长度=POWER_MOTOR_NUM), 调用者负责分配空间
 * @note   POWER_CTRL_ENABLE=0 时直接透传 pid_output 到 output
 */
void PowerCtrl_GetLimitedOutput(PowerCtrl_t *ctrl, PowerObj_t objs[POWER_MOTOR_NUM], float output[POWER_MOTOR_NUM]);

/**
 * @brief  获取功率状态 (供调试)
 * @param  ctrl         功率控制器指针
 * @return PowerStatus_t 指针
 */
const PowerStatus_t* PowerCtrl_GetStatus(const PowerCtrl_t *ctrl);

/* ----------------------------------------------------------------
 * 能量环接口 (ENERGY_LOOP_ENABLE=1 时才有实际效果)
 * ---------------------------------------------------------------- */

/**
 * @brief  更新能量环反馈值 (需要裁判系统或电容数据)
 * @param  ctrl             功率控制器指针
 * @param  energy_feedback  当前能量反馈值 (J)
 * @param  dt               控制周期 (s)
 * @note   ENERGY_LOOP_ENABLE=0 时此函数为空操作
 */
void PowerCtrl_UpdateEnergyLoop(PowerCtrl_t *ctrl, float energy_feedback, float dt);

/* ----------------------------------------------------------------
 * RLS接口 (RLS_ENABLE=1 且 is_enabled=1 时才更新参数)
 * ---------------------------------------------------------------- */

/**
 * @brief  用实测功率更新RLS参数辨识
 * @param  ctrl             功率控制器指针
 * @param  measured_power   实测总功率 (W), 来自裁判系统或电容
 * @param  objs             当前周期的电机数据
 * @note   RLS_ENABLE=0 时此函数为空操作
 */
void PowerCtrl_UpdateRLS(PowerCtrl_t *ctrl, float measured_power, const PowerObj_t objs[POWER_MOTOR_NUM]);

/**
 * @brief  启用/禁用RLS在线辨识
 * @param  ctrl     功率控制器指针
 * @param  enable   1=启用, 0=禁用
 */
void PowerCtrl_SetRLSEnable(PowerCtrl_t *ctrl, uint8_t enable);

float EstimateChassisPower(const PowerCtrl_t *ctrl,
                                  float left_output,
                                  float right_output,
                                  float left_omega,
                                  float right_omega);



float SolvePowerScale(const PowerCtrl_t *ctrl,
                             float left_fixed_output,
                             float left_scalable_output,
                             float right_fixed_output,
                             float right_scalable_output,
                             float left_omega,
                             float right_omega,
                             float max_power); 

                               

#ifdef __cplusplus
}
#endif

#endif /* __POWER_CTRL_H */