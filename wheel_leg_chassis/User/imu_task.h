#ifndef __IMU_TASK_H__
#define __IMU_TASK_H__

#include "cmsis_os.h"
#include "main.h"
#include "BMI088driver.h"
#include "head.h"
#include "arm_math.h"
#include "stm32h7xx_hal.h"

#define INS_YAW_ADDRESS_OFFSET	 0
#define INS_PITCH_ADDRESS_OFFSET 1
#define INS_ROLL_ADDRESS_OFFSET	 2

#define INS_GYRO_X_ADDRESS_OFFSET 0
#define INS_GYRO_Y_ADDRESS_OFFSET 1
#define INS_GYRO_Z_ADDRESS_OFFSET 2

#define FIR_ORDER    25          // 滤波器阶数（25阶）
#define FIR_LEN      26  // 系数个数=26
#define Fs           1000.0f     // 采样率=1000Hz
#define FIR_BLOCK_SIZE 1         // 实时滤波：每次处理1个点

// 使用与 INS_task.h 类似的结构体来管理IMU数据
extern bmi088_real_data_t bmi088_real_data;

// 任务入口函数
void ImuTask_Entry(void const * argument);

// 获取姿态角的函数
const fp32* get_imu_angle_point(void);
// 获取IMU所有数据的函数
const bmi088_real_data_t* get_imu_data_point(void);

#endif

