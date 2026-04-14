#ifndef S_CURVE_FILTER_H
#define S_CURVE_FILTER_H

#include <math.h>
#include <stdint.h>
#include "main.h"

// 浮点类型定义，方便根据精度需求调整


// S曲线滤波器结构体
typedef struct {
    float dt;           // 控制周期(秒)
    float v_max;        // 最大速度
    float a_max;        // 最大加速度  
    float j_max;        // 最大加加速度
    
    float current_v;    // 当前速度
    float current_a;    // 当前加速度
    float current_p;    // 当前位置
    
    float a_cutoff;     // 加速度低通截止频率(Hz)
    float a_lpf_alpha;  // 低通滤波器系数
    float a_filtered;   // 滤波后的加速度
} SCurveFilter_t;

// 函数声明
void SCurveFilter_Init(SCurveFilter_t *filter, 
                      float dt, float v_max, 
                      float a_max, float j_max);

void SCurveFilter_Update(SCurveFilter_t *filter, float v_target,
                        float *current_v, float *current_a);

void SCurveFilter_Reset(SCurveFilter_t *filter);

// ============================================
// [新增] 变腿长LQR增益矩阵查找表
// ============================================

// 查找表配置参数
#define K_TABLE_LEN_MIN     15.0f   // 最小腿长 (cm)
#define K_TABLE_LEN_MAX     40.0f   // 最大腿长 (cm)
#define K_TABLE_STEP        1.0f    // 步长 (cm)
#define K_TABLE_SIZE        26      // 表格大小 (40-15+1 = 26)

// 预计算的K矩阵表: [腿长索引][4行][10列]
// 索引0对应15cm, 索引1对应16cm, ..., 索引25对应40cm
extern const float K_Matrix_Table[K_TABLE_SIZE][4][10];

// 查表函数声明
// [方案A] 简单取整查表 (快速, 精度±0.5cm)
void K_Lookup_Simple(float leg_len_cm, float K_out[4][10]);

// [方案B] 线性插值查表 (精度高, 略慢)
void K_Lookup_Interpolate(float leg_len_cm, float K_out[4][10]);

#endif