#include "stm32h7xx_hal.h"
#include "main.h"
#include "dj_motor.h"
#include "communicate_task.h"
#include "detect_task.h"  // [新增] 引入检测头文件
#include <string.h>
//电机数据读取
#define get_motor_measure(ptr, data)                                 \
{                                                                    \
	(ptr)->last_ecd = (ptr)->ecd;                                      \
	(ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);               \
	(ptr)->rpm = -(uint16_t)((data)[2] << 8 | (data)[3]);         			 \
	(ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);     \
	(ptr)->temperate = (data)[6];                                      \
}


//定义yaw，pitch,摩擦轮电机数据结构体
motor_measure_t yaw_motor,wheel_motor[2];
SuperPower_data_t SuperPower_data;

//Can2回调	
void fdcan2_rx_callback(void)
{
    uint16_t rec_id;
    uint8_t rx_data[8] = {0};

    FDCAN_RxHeaderTypeDef pRxHeader;
    if (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &pRxHeader, rx_data) == HAL_OK) 
    {
        rec_id = pRxHeader.Identifier;
        switch(rec_id)
        {
            case CAN_WHEEL_L_ID: // 左轮电机反馈
                get_motor_measure(&wheel_motor[Wheel_L], rx_data);
                break;
            case CAN_WHEEL_R_ID: // 右轮电机反馈
                get_motor_measure(&wheel_motor[Wheel_R], rx_data);
                break;
            case CAN_YAW_MOTOR_ID: // YAW电机反馈
                get_motor_measure(&yaw_motor, rx_data);
                break;
            case GIMBAL_ID: // [修改] 云台板数据接收
                get_gimbal_data(&gimbal_data, rx_data);
                break;
						case 0x211:
				       memcpy(&SuperPower_data.voltage,&rx_data[0],4);
				       memcpy(&SuperPower_data.current_power, &rx_data[4],4);
						    break;
						
        }	
    }
}



void fdcan3_rx_callback(void)
{
    uint16_t rec_id;
    uint8_t rx_data[8] = {0};

    FDCAN_RxHeaderTypeDef pRxHeader;
    if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &pRxHeader, rx_data) == HAL_OK) 
    {
        rec_id = pRxHeader.Identifier;
        switch(rec_id)
        {
            case CAN_WHEEL_L_ID: // 左轮电机反馈
                get_motor_measure(&wheel_motor[Wheel_L], rx_data);
                break;
            case CAN_WHEEL_R_ID: // 右轮电机反馈
                get_motor_measure(&wheel_motor[Wheel_R], rx_data);
                break;
            case CAN_YAW_MOTOR_ID: // YAW电机反馈
                get_motor_measure(&yaw_motor, rx_data);
                break;
            case GIMBAL_ID: // [修改] 云台板数据接收
                get_gimbal_data(&gimbal_data, rx_data);
                break;
        }	
    }
}





void CAN_cmd_wheel(int16_t L_wheel_current, int16_t R_wheel_current)
{
    FDCAN_TxHeaderTypeDef tx_header;
    uint8_t data[8] = {0};
    tx_header.Identifier = CAN_WHEEL_ALL_ID; // 0x200
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;
    data[4] = (L_wheel_current >> 8);
    data[5] = L_wheel_current;
    data[6]= (R_wheel_current >> 8);
    data[7] = R_wheel_current;
		data[0] = 0;
		data[1] = 0;
		data[2] = 0;
		data[3] = 0;
//    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0)
//    {
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_header, data);
//    }
}
//yaw
const motor_measure_t *get_gimbal_yaw_motor_measure_point(void)
{
    return &yaw_motor;
}
//wheel
const motor_measure_t *get_wheel_motor_measure_point(uint8_t id)
{
    if (id < 2)
    {
        return &wheel_motor[id];
    }
    return NULL;
}

void CAN_cmd_SuperPower(uint16_t max_chassis_power)
{
	FDCAN_TxHeaderTypeDef Cap_tx_message;
	uint8_t Capdata_send_data[2];	
	uint32_t send_mail_box;
	
	Cap_tx_message.Identifier = 0x210;
	Cap_tx_message.IdType = FDCAN_STANDARD_ID;
	Cap_tx_message.TxFrameType = FDCAN_DATA_FRAME;
  Cap_tx_message.DataLength = FDCAN_DLC_BYTES_2;
  Cap_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Cap_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
  Cap_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
  Cap_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Cap_tx_message.MessageMarker = 0;
	
	
	Capdata_send_data[0] = max_chassis_power;//当前等级地盘限制最大功率
	
	Capdata_send_data[1] = max_chassis_power>>8;//底盘缓冲功率
//	Capdata_send_data[2] = power_buffer;
//	
//	Capdata_send_data[3] = mode;//模式
//	
//	Capdata_send_data[4] = voletage>>8;//裁判系统反馈的输出电压大小
//	Capdata_send_data[5] = voletage;	
//	
//	Capdata_send_data[6] = current>>8;//裁判系统反馈的输出电流大小
//	Capdata_send_data[7] = current;		
	
	/*
	Capdata_send_data[0] = max_chassis_power;
	Capdata_send_data[1] = power_buffer >> 8;
	Capdata_send_data[2] = power_buffer;
	
	Capdata_send_data[3] = mode;
	*/
	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2,&Cap_tx_message,Capdata_send_data);
	
}