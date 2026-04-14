#include "imu_task.h"
#include "bmi088driver.h"
#include "MahonyAHRS.h"
#include "tim.h"
#include "vofa.h"
#include <math.h>
#include <string.h> // [新增] 用于memset
// #include "pid.h" // 如果需要使用PID库进行温控，请取消注释

// 全局IMU数据结构体
bmi088_real_data_t bmi088_real_data;
// 陀螺仪零漂补偿值
static fp32 gyro_offset[3] = {0.0f, 0.0f, 0.0f};
// [新增] 加速度计零漂补偿值
static fp32 accel_offset[3] = {0.0f, 0.0f, 0.0f};
// [新增] 欧拉角零漂补偿值
static fp32 angle_offset[3] = {0.0f, 0.0f, 0.0f};

// 如果需要温控，请取消注释
// static pid_type_def imu_temp_pid;
// static const fp32 imu_temp_PID[3] = {100.0f, 50.0f, 10.0f}; // Kp, Ki, Kd
// static void imu_temp_control(fp32 temp);

// 函数声明
static void AHRS_init(fp32 quat[4]);
static void GetAngle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll);
// [修改] 函数声明更新
static void imu_data_calibrate(void);
static void imu_angle_calibrate(void);
static void imu_offset_remove(fp32 gyro[3], fp32 accel[3]);

fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};  

static void AHRS_init(fp32 quat[4])
{
    quat[0] = 1.0f;
    quat[1] = 0.0f;
    quat[2] = 0.0f;
    quat[3] = 0.0f;
}

static void GetAngle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll)
{
    *yaw = atan2f(2.0f*(q[0]*q[3]+q[1]*q[2]), 2.0f*(q[0]*q[0]+q[1]*q[1])-1.0f);
    *pitch = asinf(-2.0f*(q[1]*q[3]-q[0]*q[2]));
    *roll = atan2f(2.0f*(q[0]*q[1]+q[2]*q[3]),2.0f*(q[0]*q[0]+q[3]*q[3])-1.0f);
}

// [修改] 陀螺仪零飘校准 (1500次)，删除加速度计校准
static void imu_data_calibrate(void)
{
    uint16_t sap_num = 1500; 
    
    // 清零偏移量
    memset(gyro_offset, 0, sizeof(gyro_offset));
    // memset(accel_offset, 0, sizeof(accel_offset)); // [删除] 不需要动态校准加速度计

    for(uint16_t i = 0; i < sap_num; i++)
    {
        BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
        
        // 累加陀螺仪数据
        gyro_offset[0] += bmi088_real_data.gyro[0];
        gyro_offset[1] += bmi088_real_data.gyro[1];
        gyro_offset[2] += bmi088_real_data.gyro[2];

        // [删除] 加速度计不能在上电位置随意标定，除非你能保证绝对水平且静止
        // accel_offset[0] += bmi088_real_data.accel[0];
        // accel_offset[1] += bmi088_real_data.accel[1];
        // accel_offset[2] += bmi088_real_data.accel[2];

        osDelay(1); 
    }
    
    // 计算平均值
    for(uint8_t i = 0; i < 3; i++)
    {
        gyro_offset[i] /= sap_num;
        // accel_offset[i] /= sap_num; // [删除]
    }

    // [删除] 既然不标定，就不需要计算重力扣除
    // accel_offset[2] -= 9.81f; 
}

// [新增] 欧拉角校准 (500次)
static void imu_angle_calibrate(void)
{
    uint16_t sap_num = 1000; // 采样次数设置为500
    
    memset(angle_offset, 0, sizeof(angle_offset));

    for(uint16_t i = 0; i < sap_num; i++)
    {
        BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
        
        // 先移除IMU传感器自身的零漂
        imu_offset_remove(bmi088_real_data.gyro, bmi088_real_data.accel);

        // 运行姿态解算
        MahonyAHRSupdateIMU(INS_quat, 
                            bmi088_real_data.gyro[0], bmi088_real_data.gyro[1], bmi088_real_data.gyro[2], 
                            bmi088_real_data.accel[0], bmi088_real_data.accel[1], bmi088_real_data.accel[2]);
        
        // 获取当前角度 (弧度)
        fp32 yaw, pitch, roll;
        GetAngle(INS_quat, &yaw, &pitch, &roll);

        // 累加角度
        angle_offset[0] += yaw;   // INS_YAW_ADDRESS_OFFSET
        angle_offset[1] += pitch; // INS_PITCH_ADDRESS_OFFSET
        angle_offset[2] += roll;  // INS_ROLL_ADDRESS_OFFSET

        osDelay(1);
    }

    // 计算平均值
    for(uint8_t i = 0; i < 3; i++)
    {
        angle_offset[i] /= sap_num;
    }
}

// [修改] 移除传感器零漂 (只移除陀螺仪)
static void imu_offset_remove(fp32 gyro[3], fp32 accel[3])
{
    gyro[0] -= gyro_offset[0];
    gyro[1] -= gyro_offset[1];
    gyro[2] -= gyro_offset[2];

    // [删除] 不要动加速度计的原始数据，Mahony算法需要真实的重力向量
    // accel[0] -= accel_offset[0];
    // accel[1] -= accel_offset[1];
    // accel[2] -= accel_offset[2];
}

/* USER CODE BEGIN Header_ImuTask_Entry */
/**
* @brief Function implementing the ImuTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ImuTask_Entry */
void ImuTask_Entry(void const * argument)
{
    /* USER CODE BEGIN ImuTask_Entry */
    osDelay(100); // 等待其他设备初始化
    // HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); // 如果需要温控，请取消注释
    
    while(BMI088_init())
    {
        osDelay(100);
    }
    
    // 四元数初始化
    AHRS_init(INS_quat);
    
    // [修改] 1. 传感器数据校准 (1500次)
    imu_data_calibrate();

    // [新增] 2. 欧拉角校准/归零 (500次)
    // 此时AHRS已经开始运行，前500次循环用于收敛并确定初始角度偏移
    imu_angle_calibrate();

    // 温控PID初始化，如果需要
    // PID_init(&imu_temp_pid, PID_POSITION, DATA_NORMAL, imu_temp_PID, 4500.0f, 4400.0f, NONE);

    /* Infinite loop */
    for(;;)
    {
        // 获取IMU原始数据
        BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
        
        // [修改] 移除陀螺仪和加速度计零漂
        imu_offset_remove(bmi088_real_data.gyro, bmi088_real_data.accel);
        
        // 温控，如果需要
        // imu_temp_control(bmi088_real_data.temp);

        // AHRS更新
        MahonyAHRSupdateIMU(INS_quat, bmi088_real_data.gyro[0], bmi088_real_data.gyro[1], bmi088_real_data.gyro[2], bmi088_real_data.accel[0], bmi088_real_data.accel[1], bmi088_real_data.accel[2]);
        
        // [修改] 获取欧拉角并移除初始偏移
        fp32 yaw, pitch, roll;
        GetAngle(INS_quat, &yaw, &pitch, &roll);
        
        // 减去校准得到的初始角度 (实现Tare功能)
        yaw -= angle_offset[0];
        // pitch -= angle_offset[1];
        // roll -= angle_offset[2];

        // 将弧度转换为角度并存入数据结构
        bmi088_real_data.INS_angle[0] = yaw * 57.2957795f;   // Yaw
        bmi088_real_data.INS_angle[1] = pitch * 57.2957795f; // Pitch
        bmi088_real_data.INS_angle[2] = roll * 57.2957795f;  // Roll

        // 使用vofa发送数据
        vofa_send_data(0, bmi088_real_data.INS_angle[0]); // Yaw
        vofa_send_data(1, bmi088_real_data.INS_angle[1]); // Roll
        vofa_send_data(2, bmi088_real_data.INS_angle[2]); // Pitch
        vofa_sendframetail();
        
        osDelay(1);
    }
    /* USER CODE END ImuTask_Entry */
}

// 如果需要，可以添加温控函数的实现
/*
static void imu_temp_control(fp32 temp)
{
    PID_calc(&imu_temp_pid, temp, 40.0f); // 目标温度40度
    if (imu_temp_pid.out < 0.0f)
    {
        imu_temp_pid.out = 0.0f;
    }
    if (imu_temp_pid.out > 5000.0f) // 假设PWM最大值
    {
        imu_temp_pid.out = 5000.0f;
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint16_t)imu_temp_pid.out);
}
*/

// 获取姿态角（角度）
const fp32* get_imu_angle_point(void)
{
    return bmi088_real_data.INS_angle;
}

// 获取IMU所有数据
const bmi088_real_data_t* get_imu_data_point(void)
{
    return &bmi088_real_data;
}



