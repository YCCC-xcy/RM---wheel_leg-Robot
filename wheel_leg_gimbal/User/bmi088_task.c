#include "main.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "tim.h"
#include "freertos.h"
#include "user_lib.h"
#include "STRUCT_TYPEDEF.h"
#include "bmi088_task.h"
#include "arm_math.h"
#include "MahonyAHRS.h"

bmi088_real_data_t bmi088_real_data;// 全局IMU数据结构体
static void AHRS_init(fp32 quat[4]);
static void GetAngle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll);
static void imu_offset_calibrate(fp32 gyro_cali_offset[3],fp32 accel_cali_offset[3]);
static void imu_offset_remove(fp32 gyro[3], fp32 cali_offset[3]);
static fp32 gyro_offset[3] = {0.0f, 0.0f, 0.0f};// 陀螺仪零漂补偿值
static fp32 accel_offset[3] = {0.0f, 0.0f, 0.0f};
fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};  
fp32 FIR_filtered_gyro[3];
fp32 FIR_filtered_accel[3];
const fp32 fir_coeff[FIR_LEN] = {
0.004799 ,0.005891 ,0.008844, 0.013645 ,0.020125, 0.027959 ,0.036694 ,0.045779,0.054611, 0.062580 ,
0.069123, 0.073770, 0.076181 ,0.076181 ,0.073770, 0.069123, 0.062580, 0.054611 ,0.045779, 0.036694 ,
0.027959 ,0.020125 ,0.013645 ,0.008844 ,0.005891, 0.004799
};
// CMSIS-DSP库需要的实例和状态缓冲区
arm_fir_instance_f32 fir_gyro_x, fir_gyro_y, fir_gyro_z;
arm_fir_instance_f32 fir_accel_x, fir_accel_y, fir_accel_z;
fp32 fir_state_gyro_x[FIR_LEN + FIR_BLOCK_SIZE - 1];
fp32 fir_state_gyro_y[FIR_LEN + FIR_BLOCK_SIZE - 1];
fp32 fir_state_gyro_z[FIR_LEN + FIR_BLOCK_SIZE - 1];
fp32 fir_state_accel_x[FIR_LEN + FIR_BLOCK_SIZE - 1];
fp32 fir_state_accel_y[FIR_LEN + FIR_BLOCK_SIZE - 1];
fp32 fir_state_accel_z[FIR_LEN + FIR_BLOCK_SIZE - 1];

static void apply_fir_filter(arm_fir_instance_f32 *fir_instance, fp32 input, fp32 *output)
{
    arm_fir_f32(fir_instance, &input, output, FIR_BLOCK_SIZE);
}

static void init_all_filters(void)
{
    // 初始化陀螺仪滤波器
    arm_fir_init_f32(&fir_gyro_x, FIR_LEN, (fp32*)fir_coeff, fir_state_gyro_x, FIR_BLOCK_SIZE);
    arm_fir_init_f32(&fir_gyro_y, FIR_LEN, (fp32*)fir_coeff, fir_state_gyro_y, FIR_BLOCK_SIZE);
    arm_fir_init_f32(&fir_gyro_z, FIR_LEN, (fp32*)fir_coeff, fir_state_gyro_z, FIR_BLOCK_SIZE);
    
    // 初始化加速度计滤波器
    arm_fir_init_f32(&fir_accel_x, FIR_LEN, (fp32*)fir_coeff, fir_state_accel_x, FIR_BLOCK_SIZE);
    arm_fir_init_f32(&fir_accel_y, FIR_LEN, (fp32*)fir_coeff, fir_state_accel_y, FIR_BLOCK_SIZE);
    arm_fir_init_f32(&fir_accel_z, FIR_LEN, (fp32*)fir_coeff, fir_state_accel_z, FIR_BLOCK_SIZE);
}

static void AHRS_init(fp32 quat[4])
{
    quat[0] = 1.0f;
    quat[1] = 0.0f;
    quat[2] = 0.0f;
    quat[3] = 0.0f;
}

static void GetAngle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll)
{
    // quaternion q[0] = w, q[1] = x, q[2] = y, q[3] = z
    *roll = atan2f(2.0f*(q[0]*q[1] + q[2]*q[3]), 1.0f - 2.0f*(q[1]*q[1] + q[2]*q[2]));
    *pitch = asinf(2.0f*(q[0]*q[2] - q[3]*q[1]));
    *yaw = atan2f(2.0f*(q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f*(q[2]*q[2] + q[3]*q[3]));
}


// 陀螺仪零点漂移校准
static void imu_offset_calibrate(fp32 gyro_cali_offset[3],fp32 accel_cali_offset[3])
{
    uint16_t sap_num = 2000; // 采样次数
    
    gyro_cali_offset[0]=0;
    gyro_cali_offset[1]=0;
    gyro_cali_offset[2]=0;
    accel_cali_offset[0]=0;
    accel_cali_offset[1]=0;
    accel_cali_offset[2]=0;    
	for(uint16_t i = 0; i < sap_num; i++)
    {
        BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
        gyro_cali_offset[0] += bmi088_real_data.gyro[0];
        gyro_cali_offset[1] += bmi088_real_data.gyro[1];
        gyro_cali_offset[2] += bmi088_real_data.gyro[2];
        accel_cali_offset[0] += bmi088_real_data.accel[0];
        accel_cali_offset[1] += bmi088_real_data.accel[1];
        accel_cali_offset[2] += bmi088_real_data.accel[2];
        osDelay(1); // 每次采样之间稍作延时
    }
    gyro_cali_offset[0] /= sap_num;
    gyro_cali_offset[1] /= sap_num;
    gyro_cali_offset[2] /= sap_num;
    accel_cali_offset[0] /= sap_num;
    accel_cali_offset[1] /= sap_num;
    accel_cali_offset[2] /= sap_num;
}

// 移除陀螺仪零漂
static void imu_offset_remove(fp32 gyro[3], fp32 cali_offset[3])
{
    gyro[0] -= cali_offset[0];
    gyro[1] -= cali_offset[1];
    gyro[2] -= cali_offset[2];
}

#define OX -0.022015
#define OY -0.021648
#define OZ 0.035896

#define FRX 9.688571
#define FRY 9.744317
#define FRZ 9.782931

static void imu_acc_calibrate(fp32 acc[3])
{
    acc[0] = (acc[0] - OX) / FRX * 9.81;
    acc[1] = (acc[1] - OY) / FRY * 9.81;
    acc[2] = (acc[2] - OZ) / FRZ * 9.81;
}

/**
************************************************************************
* @brief:      	IMU_TempCtrlTask(void const * argument)
* @param:       argument - 任务参数
* @retval:     	void
* @details:    	IMU温度控制任务函数
************************************************************************
**/
void bmi088_task(void const * argument)
{
    osDelay(100); // 等待其他设备初始化
    
    while(BMI088_init())
    {
        osDelay(100);
    }
	
    init_all_filters();

    // 四元数初始化
    AHRS_init(INS_quat);
    
    // 陀螺仪零漂校准
    imu_offset_calibrate(gyro_offset,accel_offset);
    
    

    
    /* Infinite loop */
    for(;;)
    {
        // 获取IMU原始数据
        BMI088_read(bmi088_real_data.original_gyro, bmi088_real_data.original_accel, &bmi088_real_data.temp);
		    imu_acc_calibrate(bmi088_real_data.original_accel);
        // 陀螺仪滤波
		    apply_fir_filter(&fir_gyro_x, bmi088_real_data.original_gyro[0], &FIR_filtered_gyro[0]);
        apply_fir_filter(&fir_gyro_y, bmi088_real_data.original_gyro[1], &FIR_filtered_gyro[1]);
        apply_fir_filter(&fir_gyro_z, bmi088_real_data.original_gyro[2], &FIR_filtered_gyro[2]);
        // 加速度计滤波
        apply_fir_filter(&fir_accel_x, bmi088_real_data.original_accel[0], &FIR_filtered_accel[0]);
        apply_fir_filter(&fir_accel_y, bmi088_real_data.original_accel[1], &FIR_filtered_accel[1]);
        apply_fir_filter(&fir_accel_z, bmi088_real_data.original_accel[2], &FIR_filtered_accel[2]);
        // 将滤波后的数据复制到主数据结构
        for(int i = 0; i < 3; i++) {
            bmi088_real_data.gyro[i] = FIR_filtered_gyro[i];
            bmi088_real_data.accel[i] = FIR_filtered_accel[i];
        }	
        // 移除陀螺仪零漂
        imu_offset_remove(bmi088_real_data.gyro, gyro_offset);

        // AHRS更新
        MahonyAHRSupdateIMU(INS_quat, bmi088_real_data.gyro[0], bmi088_real_data.gyro[1], bmi088_real_data.gyro[2], bmi088_real_data.accel[0], bmi088_real_data.accel[1], bmi088_real_data.accel[2]);
        
        // 获取欧拉角（弧度）
        GetAngle(INS_quat, bmi088_real_data.INS_angle + INS_YAW_ADDRESS_OFFSET, bmi088_real_data.INS_angle + INS_PITCH_ADDRESS_OFFSET, bmi088_real_data.INS_angle + INS_ROLL_ADDRESS_OFFSET);
        
        // 将弧度转换为角度
        for(uint8_t i = 0; i < 3; i++)
        {
            if(i==1)
            {
                bmi088_real_data.INS_angle[i] *= 57.2957795f;
            }else
            {
                bmi088_real_data.INS_angle[i] *= -57.2957795f;
            }
            
        }
        //bmi088_real_data.INS_angle[0]=bmi088_real_data.INS_angle[0]+delta_ecd;
        // 使用vofa发送数据
        //  vofa_send_data(0, bmi088_real_data.INS_angle[0]); // Yaw
        //  vofa_send_data(1, bmi088_real_data.INS_angle[1]); // Pitch
        // vofa_send_data(2, bmi088_real_data.INS_angle[2]); // Roll
        //  vofa_sendframetail();    
//printf("%f,%f,%f,%f\n",gimbal_move.gimbal_motor_angle_set[0],bmi088_real_data.INS_angle[0],gimbal_move.gimbal_motor_angle_set[1],bmi088_real_data.INS_angle[2]);        
        osDelay(1);
    }
}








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

