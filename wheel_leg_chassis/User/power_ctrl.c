#include "power_ctrl.h"
#include <math.h>
#include <string.h>

/* ================================================================
 * 内部辅助函数
 * ================================================================ */
static float ClipFloat_limit(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}
static inline float _clamp(float val, float min_val, float max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

static inline int _float_near_zero(float a)
{
    return (fabsf(a) < 1e-5f);
}

/* ================================================================
 * 初始化与配置
 * ================================================================ */

void PowerCtrl_Init(PowerCtrl_t *ctrl, float max_power, float k1, float k2, float k3)
{
    if (ctrl == NULL) return;

    memset(ctrl, 0, sizeof(PowerCtrl_t));

    /* 模型参数 */
    ctrl->k1 = k1;
    ctrl->k2 = k2;
    ctrl->k3 = k3;

    /* 功率限制 */
    ctrl->user_max_power = _clamp(max_power, POWER_MIN_LIMIT, 999.0f);
    ctrl->base_max_power = ctrl->user_max_power;
    ctrl->full_max_power = ctrl->user_max_power;

    /* 初始化RLS (默认禁用, 使用固定参数) */
    RLS_Init(&ctrl->rls, 1e-3f, 0.9999f, k1, k2);

    /* 能量环初始化 */
#if ENERGY_LOOP_ENABLE
    ctrl->energy_feedback   = 0.0f;
    ctrl->energy_error_last = 0.0f;
#endif

    /* 状态信息同步 */
    ctrl->status.k1             = k1;
    ctrl->status.k2             = k2;
    ctrl->status.k3             = k3;
    ctrl->status.user_max_power = ctrl->user_max_power;

    ctrl->is_initialized = 1;
}

void PowerCtrl_SetMaxPower(PowerCtrl_t *ctrl, float max_power)
{
    if (ctrl == NULL) return;
    ctrl->user_max_power        = _clamp(max_power, POWER_MIN_LIMIT, 999.0f);
    ctrl->status.user_max_power = ctrl->user_max_power;
}

/* ================================================================
 * 功率预测
 * ================================================================ */

float PowerCtrl_EstimateSinglePower(const PowerCtrl_t *ctrl, float torque, float omega, int n)
{
    if (ctrl == NULL) return 0.0f;

    float p_mech  = torque * omega;                                          /* τ·Ω: 有效机械功率  */
    float p_spd   = ctrl->k1 * fabsf(omega);                                /* k1|Ω|: 转速损耗    */
    float p_cur   = ctrl->k2 * torque * torque;                             /* k2·τ²: 铜损        */
    float p_sta   = (n > 0) ? (ctrl->k3 / (float)n) : 0.0f;                /* k3/n: 静态损耗均摊 */

    return p_mech + p_spd + p_cur + p_sta;
}

/* ================================================================
 * 内部: 解一元二次方程, 求最大允许力矩
 *
 * 方程: k2·τ² + ω·τ + (k1|ω| + k3/n - P_alloc) = 0
 * ================================================================ */
static float _solve_max_torque(float k2, float omega, float k1,
                                float k3_n, float p_alloc, float pid_sign)
{
    float A = k2;
    float B = omega;
    float C = k1 * fabsf(omega) + k3_n - p_alloc;

    /* A≈0 退化为线性方程 */
    if (fabsf(A) < 1e-8f)
    {
        if (fabsf(B) < 1e-8f) return 0.0f;
        return -C / B;
    }

    float discriminant = B * B - 4.0f * A * C;

    if (discriminant <= 0.0f)
    {
        /* 无实根或重根: τ = -B/(2A) */
        return -B / (2.0f * A);
    }

    /* 有两个实根, 取与PID输出同号的根 */
    float sqrt_disc = sqrtf(discriminant);
    if (pid_sign >= 0.0f)
        return (-B + sqrt_disc) / (2.0f * A);  /* 较大根 */
    else
        return (-B - sqrt_disc) / (2.0f * A);  /* 较小根 */
}

/* ================================================================
 * 核心接口: 功率限幅输出
 * ================================================================ */

void PowerCtrl_GetLimitedOutput(PowerCtrl_t          *ctrl,
                                PowerObj_t            objs[POWER_MOTOR_NUM],
                                float                 output[POWER_MOTOR_NUM])
{
    if (ctrl == NULL || objs == NULL || output == NULL) return;

    /* --------------------------------------------------------
     * POWER_CTRL_ENABLE = 0: 零计算开销直接透传
     * -------------------------------------------------------- */
#if !POWER_CTRL_ENABLE
    for (int i = 0; i < POWER_MOTOR_NUM; i++)
        output[i] = objs[i].pid_output;
    return;

#else /* POWER_CTRL_ENABLE = 1 */

    const float k0 = OUTPUT_TO_TORQUE;   /* 电调输出值 → 力矩 (N·m) */

    /* --------------------------------------------------------
     * 步骤1: 计算每路指令功率、速度误差
     * -------------------------------------------------------- */
    float cmd_power[POWER_MOTOR_NUM];
    float cmd_error[POWER_MOTOR_NUM];
    float sum_cmd_power    = 0.0f;
    float sum_error        = 0.0f;
    float sum_pos_power    = 0.0f;    /* 正功率电机总功率 */
    float allocatable_power;          /* 可分配总功率池   */

    /* 能量环决定实际功率上限 */
#if ENERGY_LOOP_ENABLE
    float max_power = _clamp(ctrl->user_max_power,
                              ctrl->base_max_power,
                              ctrl->full_max_power);
#else
    float max_power = ctrl->user_max_power;
#endif

    allocatable_power = max_power;

    for (int i = 0; i < POWER_MOTOR_NUM; i++)
    {
        float torque_i = objs[i].pid_output * k0;
        float omega_i  = objs[i].cur_av;

        cmd_power[i] = PowerCtrl_EstimateSinglePower(ctrl, torque_i, omega_i, POWER_MOTOR_NUM);
        cmd_error[i] = fabsf(objs[i].set_av - objs[i].cur_av);

        sum_cmd_power += cmd_power[i];

        if (cmd_power[i] <= 0.0f || _float_near_zero(cmd_power[i]))
        {
            /* 负功率: 回收能量进入分配池 */
            allocatable_power += (-cmd_power[i]);
        }
        else
        {
            sum_error     += cmd_error[i];
            sum_pos_power += cmd_power[i];
        }
    }

    /* 更新调试状态 */
    ctrl->status.sum_power_cmd    = sum_cmd_power;
    ctrl->status.max_power_limited = max_power;

    /* --------------------------------------------------------
     * 步骤2: 未超限 → 直接透传
     * -------------------------------------------------------- */
    if (sum_cmd_power <= max_power)
    {
        for (int i = 0; i < POWER_MOTOR_NUM; i++)
            output[i] = objs[i].pid_output;

        /* 更新状态 */
        float eff = 0.0f;
        for (int i = 0; i < POWER_MOTOR_NUM; i++)
            eff += objs[i].pid_output * k0 * objs[i].cur_av;

        ctrl->status.effective_power = eff;
        ctrl->status.estimated_power = sum_cmd_power;
        ctrl->status.power_loss      = sum_cmd_power - eff;
        ctrl->status.k1              = ctrl->k1;
        ctrl->status.k2              = ctrl->k2;
        ctrl->status.k3              = ctrl->k3;
        return;
    }

    /* --------------------------------------------------------
     * 步骤3: 超限 → 功率分配 + 解方程
     * -------------------------------------------------------- */

    /* 计算大P分配置信度 k_coe */
    float k_coe;
    if (sum_error >= ERROR_POWER_DIST_SET)
        k_coe = 1.0f;
    else if (sum_error <= PROP_POWER_DIST_SET)
        k_coe = 0.0f;
    else
        k_coe = (sum_error - PROP_POWER_DIST_SET) /
                (ERROR_POWER_DIST_SET - PROP_POWER_DIST_SET);

    for (int i = 0; i < POWER_MOTOR_NUM; i++)
    {
        /* 负功率电机直接透传 */
        if (cmd_power[i] <= 0.0f || _float_near_zero(cmd_power[i]))
        {
            output[i] = objs[i].pid_output;
            continue;
        }

        /* 计算功率分配权重 (大P + 等比 混合) */
        float w_err  = (sum_error > 1e-6f)
                           ? (cmd_error[i] / sum_error)
                           : (1.0f / POWER_MOTOR_NUM);
        float w_prop = (sum_pos_power > 1e-6f)
                           ? (cmd_power[i] / sum_pos_power)
                           : (1.0f / POWER_MOTOR_NUM);
        float weight = k_coe * w_err + (1.0f - k_coe) * w_prop;

        float p_alloc  = weight * allocatable_power;
        float omega_i  = objs[i].cur_av;
        float k3_n     = ctrl->k3 / (float)POWER_MOTOR_NUM;
        float pid_sign = (objs[i].pid_output >= 0.0f) ? 1.0f : -1.0f;

        /* 解一元二次方程, 得到允许的最大力矩 */
        float max_torque = _solve_max_torque(ctrl->k2, omega_i,
                                              ctrl->k1, k3_n,
                                              p_alloc, pid_sign);

        /* 力矩 → 电调输出值, 幅值夹紧到 pid_max_output */
        float max_output = fabsf(max_torque / k0);
        max_output = _clamp(max_output, 0.0f, fabsf(objs[i].pid_max_output));

        output[i] = pid_sign * max_output;
    }

    /* 更新限幅后状态 */
    float eff = 0.0f, est = 0.0f;
    for (int i = 0; i < POWER_MOTOR_NUM; i++)
    {
        float tau_out = output[i] * k0;
        eff += tau_out * objs[i].cur_av;
        est += PowerCtrl_EstimateSinglePower(ctrl, tau_out, objs[i].cur_av, POWER_MOTOR_NUM);
    }
    ctrl->status.effective_power = eff;
    ctrl->status.estimated_power = est;
    ctrl->status.power_loss      = est - eff;
    ctrl->status.k1              = ctrl->k1;
    ctrl->status.k2              = ctrl->k2;
    ctrl->status.k3              = ctrl->k3;

#endif /* POWER_CTRL_ENABLE */
}

/* ================================================================
 * 状态查询
 * ================================================================ */

const PowerStatus_t* PowerCtrl_GetStatus(const PowerCtrl_t *ctrl)
{
    if (ctrl == NULL) return NULL;
    return &ctrl->status;
}

/* ================================================================
 * 能量环 (ENERGY_LOOP_ENABLE=1 时生效)
 * ================================================================ */

void PowerCtrl_UpdateEnergyLoop(PowerCtrl_t *ctrl, float energy_feedback, float dt)
{
#if ENERGY_LOOP_ENABLE
    if (ctrl == NULL || dt < 1e-6f) return;

    ctrl->energy_feedback = energy_feedback;

    /* 使用 sqrt 过渡函数, 高能量放开/低能量收紧 */
    float e_full = sqrtf(ENERGY_TARGET_FULL) - sqrtf(energy_feedback);
    float e_base = sqrtf(ENERGY_TARGET_BASE) - sqrtf(energy_feedback);

    /* D项 */
    float de_full = (e_full - ctrl->energy_error_last) / dt;
    ctrl->energy_error_last = e_full;

    float power_adj_full = ENERGY_LOOP_KP * e_full + ENERGY_LOOP_KD * de_full;
    float power_adj_base = ENERGY_LOOP_KP * e_base;

    ctrl->full_max_power = _clamp(ctrl->user_max_power - power_adj_full,
                                   POWER_MIN_LIMIT, 999.0f);
    ctrl->base_max_power = _clamp(ctrl->user_max_power - power_adj_base,
                                   POWER_MIN_LIMIT, 999.0f);

    /* 更新调试状态 */
    ctrl->status.energy_feedback    = energy_feedback;
    ctrl->status.energy_loop_output = power_adj_full;

#else
    (void)ctrl;
    (void)energy_feedback;
    (void)dt;
#endif
}

/* ================================================================
 * RLS 接口 (RLS_ENABLE=1 且 is_enabled=1 时生效)
 * ================================================================ */

void PowerCtrl_UpdateRLS(PowerCtrl_t *ctrl, float measured_power,
                          const PowerObj_t objs[POWER_MOTOR_NUM])
{
#if RLS_ENABLE
    if (ctrl == NULL) return;
    if (!ctrl->rls.is_enabled) return;
    if (fabsf(measured_power) < 5.0f) return;

    const float k0 = OUTPUT_TO_TORQUE;

    float effective_power = 0.0f;
    float sum_omega_abs   = 0.0f;
    float sum_torque_sq   = 0.0f;

    for (int i = 0; i < POWER_MOTOR_NUM; i++)
    {
        float tau_i   = objs[i].pid_output * k0;
        float omega_i = objs[i].cur_av;

        effective_power += tau_i * omega_i;
        sum_omega_abs   += fabsf(omega_i);
        sum_torque_sq   += tau_i * tau_i;
    }

    /* actual_loss = P_measured - ΣτΩ - k3 */
    float actual_loss = measured_power - effective_power - ctrl->k3;

    RLS_Update(&ctrl->rls, sum_omega_abs, sum_torque_sq, actual_loss);

    /* 同步辨识结果到控制器, 防止负值 */
    ctrl->k1 = (ctrl->rls.k1 > 1e-5f) ? ctrl->rls.k1 : 1e-5f;
    ctrl->k2 = (ctrl->rls.k2 > 1e-5f) ? ctrl->rls.k2 : 1e-5f;

#else
    (void)ctrl;
    (void)measured_power;
    (void)objs;
#endif
}

void PowerCtrl_SetRLSEnable(PowerCtrl_t *ctrl, uint8_t enable)
{
    if (ctrl == NULL) return;
    RLS_SetEnable(&ctrl->rls, enable);
}



float EstimateChassisPower(const PowerCtrl_t *ctrl,
                                  float left_output,
                                  float right_output,
                                  float left_omega,
                                  float right_omega)
{
    const float k0 = OUTPUT_TO_TORQUE;

    return PowerCtrl_EstimateSinglePower(ctrl, left_output * k0, left_omega, POWER_MOTOR_NUM) +
           PowerCtrl_EstimateSinglePower(ctrl, right_output * k0, right_omega, POWER_MOTOR_NUM);
}



float SolvePowerScale(const PowerCtrl_t *ctrl,
                             float left_fixed_output,
                             float left_scalable_output,
                             float right_fixed_output,
                             float right_scalable_output,
                             float left_omega,
                             float right_omega,
                             float max_power)
{
    const float k0 = OUTPUT_TO_TORQUE;
    const float k3_n = ctrl->k3 / (float)POWER_MOTOR_NUM;
    float left_fixed_torque = left_fixed_output * k0;
    float left_scalable_torque = left_scalable_output * k0;
    float right_fixed_torque = right_fixed_output * k0;
    float right_scalable_torque = right_scalable_output * k0;
    float left_abs_omega = fabsf(left_omega);
    float right_abs_omega = fabsf(right_omega);
    float A = ctrl->k2 * (left_scalable_torque * left_scalable_torque +
                          right_scalable_torque * right_scalable_torque);
    float B = left_scalable_torque * left_omega + right_scalable_torque * right_omega +
              2.0f * ctrl->k2 * (left_fixed_torque * left_scalable_torque +
                                 right_fixed_torque * right_scalable_torque);
    float C = left_fixed_torque * left_omega + right_fixed_torque * right_omega +
              ctrl->k1 * (left_abs_omega + right_abs_omega) +
              ctrl->k2 * (left_fixed_torque * left_fixed_torque +
                          right_fixed_torque * right_fixed_torque) +
              2.0f * k3_n - max_power;

    if (C >= 0.0f)
    {
        return 0.0f;
    }

    if (fabsf(A) < 1e-8f)
    {
        if (fabsf(B) < 1e-8f)
        {
            return 1.0f;
        }

        return ClipFloat_limit((-C) / B, 0.0f, 1.0f);
    }

    {
        float discriminant = B * B - 4.0f * A * C;

        if (discriminant <= 0.0f)
        {
            return ClipFloat_limit((-B) / (2.0f * A), 0.0f, 1.0f);
        }

        {
            float sqrt_disc = sqrtf(discriminant);
            float root_1 = (-B + sqrt_disc) / (2.0f * A);
            float root_2 = (-B - sqrt_disc) / (2.0f * A);
            float scale = 0.0f;

            if (root_1 >= 0.0f && root_1 <= 1.0f)
            {
                scale = root_1;
            }
            if (root_2 >= 0.0f && root_2 <= 1.0f && root_2 > scale)
            {
                scale = root_2;
            }

            return ClipFloat_limit(scale, 0.0f, 1.0f);
        }
    }
}