#include "main.h"
#include "bsp_fdcan.h"
#include "fdcan.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "detect_task.h"
#include "communicate_task.h"
extern chassis_data_t chassis_data;
extern FDCAN_HandleTypeDef hfdcan3;
#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }


static motor_measure_t motor_DJ[4];

		
static FDCAN_TxHeaderTypeDef  DJ_tx_message;
static uint8_t              DJ_can_send_data[8];
		
static FDCAN_TxHeaderTypeDef  YAW_tx_message;
static uint8_t              YAW_can_send_data[2];		


void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
	FDCAN_RxHeaderTypeDef pRxHeader;
	uint8_t rx_data[8];
	if(hfdcan == &hfdcan1)
		{
			if(HAL_FDCAN_GetRxMessage(&hfdcan1,FDCAN_RX_FIFO1, &pRxHeader, rx_data)==HAL_OK)
			{
					switch(pRxHeader.Identifier)
					{
						case CHASSIS_ID:
						{
							get_chassis_data(&chassis_data, rx_data);
							break;
					  }
					  case CAN_YAW_ID:
						{
							get_motor_measure(&motor_DJ[0], rx_data);
							break;
					  }
					case CAN_TRIGGER_ID:
						{
							get_motor_measure(&motor_DJ[1], rx_data);
							break;
					  }
					case CAN_FIRE_R_ID:
						{
							get_motor_measure(&motor_DJ[2], rx_data);
							break;
					  }
          case CAN_FIRE_L_ID:						
					 {
							get_motor_measure(&motor_DJ[3], rx_data);
							break;
					  }
					default:
					{
							break;
					}			
				 }
	   }
	 }	
}		
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef pRxHeader;
	uint8_t rx_data[8];

	 if(hfdcan == &hfdcan2)
		{
			if(HAL_FDCAN_GetRxMessage(&hfdcan2,FDCAN_RX_FIFO0, &pRxHeader, rx_data)==HAL_OK)
			{
			switch (pRxHeader.Identifier)
			{
					case 0x11:
					{
						dm_motor_fbdata(&motor[MotorPitch], rx_data);
						receive_motor_data(&motor[MotorPitch], rx_data);
						detect_hook(PITCH_TOE);
						break;
					}
					default:
					{
						break;
					}			
		   }
	   }
   }
   else if(hfdcan == &hfdcan3)
		{
			if(HAL_FDCAN_GetRxMessage(&hfdcan3,FDCAN_RX_FIFO1, &pRxHeader, rx_data)==HAL_OK)
			{
					switch (pRxHeader.Identifier)
				{
					case 0x333:
					{

					}
					default:
					{
						break;
					}			
			 }
		  }
		}
}


void CAN_cmd_DJ(int16_t motor1, int16_t motor2, int16_t motor3)
{
	
    DJ_tx_message.Identifier = CAN_DJ_ALL_ID;
    DJ_tx_message.IdType = FDCAN_STANDARD_ID;
    DJ_tx_message.TxFrameType=FDCAN_DATA_FRAME;
    DJ_tx_message.DataLength = FDCAN_DLC_BYTES_6;
	  DJ_tx_message.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    DJ_tx_message.BitRateSwitch=FDCAN_BRS_OFF;
    DJ_tx_message.FDFormat=FDCAN_CLASSIC_CAN;
    DJ_tx_message.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    DJ_tx_message.MessageMarker=0;	
    DJ_can_send_data[0] = motor1 >> 8;
    DJ_can_send_data[1] = motor1;
    DJ_can_send_data[2] = motor2 >> 8;
    DJ_can_send_data[3] = motor2;
    DJ_can_send_data[4] = motor3 >> 8;
    DJ_can_send_data[5] = motor3;
//    DJ_can_send_data[6] = motor4 >> 8;
//    DJ_can_send_data[7] = motor4;

	
    HAL_FDCAN_AddMessageToTxFifoQ(&DJ_CAN, &DJ_tx_message, DJ_can_send_data);
}

void CAN_cmd_YAW(int16_t yaw)
{
	
    YAW_tx_message.Identifier = 0x2FF;
    YAW_tx_message.IdType = FDCAN_STANDARD_ID;
    YAW_tx_message.TxFrameType=FDCAN_DATA_FRAME;
    YAW_tx_message.DataLength = FDCAN_DLC_BYTES_2;
	  YAW_tx_message.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    YAW_tx_message.BitRateSwitch=FDCAN_BRS_OFF;
    YAW_tx_message.FDFormat=FDCAN_CLASSIC_CAN;
    YAW_tx_message.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    YAW_tx_message.MessageMarker=0;	
    YAW_can_send_data[0] = yaw >> 8;
    YAW_can_send_data[1] = yaw;
    
	
    HAL_FDCAN_AddMessageToTxFifoQ(&DJ_CAN, &YAW_tx_message, YAW_can_send_data);
}


const motor_measure_t *get_motor_measure_point(uint8_t num)
{
    return &motor_DJ[num];
}



extern FDCAN_HandleTypeDef hcan2;

