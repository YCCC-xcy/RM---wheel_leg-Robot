#ifndef __HT_MOTOR_CTRL_H
#define __HT_MOTOR_CTRL_H

#include "stdint.h"
#define MOTOR_MODE      0x01
#define RESET_MODE      0x02
#define ZERO_POSITION   0x03

#define P_MIN -95.5f    // Radians
#define P_MAX 95.5f        
#define V_MIN -45.0f    // Rad/s
#define V_MAX 45.0f
#define KP_MIN 0.0f     // N-m/rad
#define KP_MAX 500.0f
#define KD_MIN 0.0f     // N-m/rad/s
#define KD_MAX 5.0f
#define T_MIN -18.0f
#define T_MAX 18.0f

typedef struct
{
    volatile float pos;		
    volatile float vel;		
    volatile float tor;
} ht_motor_date_t;

void Motor_Init(uint32_t id);
void Mode_Control(uint32_t id,uint8_t mode);
void fdcan_send(uint32_t id,uint8_t *buf, uint8_t len);
void Motor_Control_Send(uint32_t id,float f_p, float f_v, float f_kp, float f_kd, float f_t);
void MotorControl_Start(uint32_t id);
//static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);







#endif