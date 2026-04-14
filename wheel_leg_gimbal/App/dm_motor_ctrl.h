#ifndef __DM_MOTOR_CTRL_H__
#define __DM_MOTOR_CTRL_H__
#include "main.h"
#include "dm_motor_drv.h"

extern int8_t motor_id;

extern uint32_t motor1_data_sent;
extern uint32_t motor2_data_sent;
extern uint32_t motor3_data_sent;
extern uint32_t motor4_data_sent;

extern motor_t motor[num];


typedef union
{
	float f_val;
	uint32_t u_val;
	uint8_t b_val[4];
}float_type_u;

void dm_motor_init(void);
motor_t *motor_address_get(uint8_t i);

void read_all_motor_data(motor_t *motor);
void receive_motor_data(motor_t *motor, uint8_t *data);
void MotorCtrlSend(void) ;
void MotorEnableSend(void);
float MotorGetPosition(motor_t *motor);
float MotorGetVelocity(motor_t *motor);
float MotorGetTorque(motor_t *motor);
float MotorGetPMax(motor_t *motor);
float MotorGetVMax(motor_t *motor);
void MotorSetPosition(motor_t *motor, float pos);
void MotorSetVelocity(motor_t *motor, float vel);
float deg_to_rad(float deg);
float rad_to_deg(float rad);
#endif /* __DM_MOTOR_CTRL_H__ */

