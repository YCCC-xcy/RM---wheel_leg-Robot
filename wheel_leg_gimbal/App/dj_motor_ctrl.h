#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "struct_typedef.h"
#include "main.h"
#include "fdcan.h"
#define DJ_CAN hfdcan1


/* CAN send and receive ID */
typedef enum
{	
	CAN_DJ_ALL_ID  = 0x200,
	CAN_DJ_YAW_ID  = 0x2FF,
  CAN_YAW_ID     = 0x209,
  CAN_TRIGGER_ID = 0x201,
  CAN_FIRE_R_ID  = 0x202,
	CAN_FIRE_L_ID  = 0x203,
	CHASSIS_ID     = 0x213
} can_msg_id_e;


typedef struct
{
    uint16_t ecd;				
    int16_t speed_rpm;			
    int16_t given_current;		
    uint8_t temperate;			
    int16_t last_ecd;
} motor_measure_t;



extern void CAN_cmd_DJ(int16_t motor1, int16_t motor2, int16_t motor3);
extern void CAN_cmd_YAW(int16_t yaw);


extern const motor_measure_t *get_motor_measure_point(uint8_t num)
;




#endif
