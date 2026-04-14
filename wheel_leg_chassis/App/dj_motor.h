#ifndef _Can_Receice_H
#define _Can_Receice_H

#include "stm32h7xx_hal.h" 
#include "bsp_fdcan.h"      
typedef struct
{
    uint16_t ecd;           // 转子机械角度, 范围: 0-8191 (对应编码器值)
    int16_t rpm;            // 转子转速值, 单位: r/min
    int16_t given_current;  // 电机实际输出电流值, 范围: -16384-16384
    uint8_t temperate;      // 电机温度, 单位: 摄氏度(°C)
    int16_t last_ecd;       // 上一次记录的转子机械角度, 用于计算转过的圈数

}motor_measure_t;


#define Wheel_L 0 // 左轮
#define Wheel_R 1 // 右轮

typedef enum
{
/*----------CAN总线发送ID----------*/ 
  CAN_WHEEL_ALL_ID = 0x1FF, 
/*----------CAN总线接收ID (电机反馈)----------*/
  CAN_WHEEL_L_ID = 0x207,			// 左轮电机反馈ID (电调ID:1)
  CAN_WHEEL_R_ID = 0x208,			// 右轮电机反馈ID (电调ID:2)       
/*---云台 (YAW->CAN2)---*/
  CAN_YAW_MOTOR_ID = 0x209,		// YAW轴电机反馈ID (电调ID:5, 6020电机)
/*----------板间通信ID (示例)----------*/
 GIMBAL_ID = 0x214,  // 云台板发送ID (示例)
 CHASSIS_ID = 0x213,  // 云台板发送ID (示例)
	
	
} can_msg_id_e;

typedef struct
{
   fp32      voltage;
	 fp32  current_power;

}SuperPower_data_t;


void canfilter_init_start(void);

void CAN_cmd_wheel(int16_t L_wheel_current, int16_t R_wheel_current);

const motor_measure_t *get_wheel_motor_measure_point(uint8_t id);

const motor_measure_t *get_gimbal_yaw_motor_measure_point(void);
void CAN_cmd_SuperPower(uint16_t max_chassis_power);
#endif
