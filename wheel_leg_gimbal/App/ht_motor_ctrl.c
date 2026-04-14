#include "ht_motor_ctrl.h"
#include "math.h"
#include "stdint.h"
#include "stdbool.h"
#include "bsp_fdcan.h"
#include "cmsis_os.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "detect_task.h"

ht_motor_date_t ht_motor_date[2];

void Motor_Init(uint32_t id)
{
    Mode_Control(id,MOTOR_MODE);
    osDelay(100);
    Motor_Control_Send(id,0,0,0,0,0);
    osDelay(100);
}

void Mode_Control(uint32_t id,uint8_t mode)
{
    uint8_t buf[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    switch(mode)
    {
			//正常模式
        case MOTOR_MODE:
            buf[7] = 0xFC;
            break;
      //失能模式
        case RESET_MODE:
            buf[7] = 0xFD;
        break;
      //初始化模式
        case ZERO_POSITION:
            buf[7] = 0xFE;
        break;
        
        default:
        return; /* 直接退出函数 */
    }
    fdcanx_send_data(&hfdcan2,id, buf, sizeof(buf));
}


void MotorControl_Start(uint32_t id)
{
    Motor_Init(id);
    Mode_Control(id,ZERO_POSITION);
}

void MotorControl_Stop(uint32_t id)
{
    Mode_Control(id,ZERO_POSITION);
}

/**
  * @brief  Converts a float to an unsigned int, given range and number of bits
  * @param
  * @retval 
  */
//static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
//{
//    float span = x_max - x_min;
//    float offset = x_min;
//    
//    return (uint16_t) ((x-offset)*((float)((1<<bits)-1))/span);
//}

#define LIMIT_MIN_MAX(x,min,max) (x) = (((x)<=(min))?(min):(((x)>=(max))?(max):(x)))

/**
  * @brief  converts unsigned int to float, given range and number of bits
  * @param
  * @retval 
  */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

void Motor_Control_Send(uint32_t id,float f_p, float f_v, float f_kp, float f_kd, float f_t)
{
    uint16_t p, v, kp, kd, t;
    uint8_t buf[8];
    
    /* 限制输入的参数在定义的范围内 */
    LIMIT_MIN_MAX(f_p,  P_MIN,  P_MAX);
    LIMIT_MIN_MAX(f_v,  V_MIN,  V_MAX);
    LIMIT_MIN_MAX(f_kp, KP_MIN, KP_MAX);
    LIMIT_MIN_MAX(f_kd, KD_MIN, KD_MAX);
    LIMIT_MIN_MAX(f_t,  T_MIN,  T_MAX);
    
    /* 根据协议，对float参数进行转换 */
    p = float_to_uint(f_p,      P_MIN,  P_MAX,  16);            
    v = float_to_uint(f_v,      V_MIN,  V_MAX,  12);
    kp = float_to_uint(f_kp,    KP_MIN, KP_MAX, 12);
    kd = float_to_uint(f_kd,    KD_MIN, KD_MAX, 12);
    t = float_to_uint(f_t,      T_MIN,  T_MAX,  12);
    
    /* 根据传输协议，把数据转换为CAN命令数据字段 */
    buf[0] = p>>8;
    buf[1] = p&0xFF;
    buf[2] = v>>4;
    buf[3] = ((v&0xF)<<4)|(kp>>8);
    buf[4] = kp&0xFF;
    buf[5] = kd>>4;
    buf[6] = ((kd&0xF)<<4)|(t>>8);
    buf[7] = t&0xff;
    
    /* 通过CAN接口把buf中的内容发送出去 */
    fdcanx_send_data(&hfdcan2,id, buf, sizeof(buf));
}


static inline int16_t sign12(uint16_t u12)
{
    return (int16_t)(u12 << 4) >> 4;
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef pRxHeader;
	uint8_t rx_data[8];
	uint16_t tmp_p=0;
	uint16_t tmp_v=0;
	uint16_t tmp_t=0;
	volatile float CurPosition=0;
	volatile float CurVelocity=0;
	volatile float CurTorq=0;
	
	if(hfdcan == &hfdcan2)
		{
			if(HAL_FDCAN_GetRxMessage(&hfdcan2,FDCAN_RX_FIFO0, &pRxHeader, rx_data)==HAL_OK)
			{
					switch(rx_data[0])
					{
					case 0x01:						
					{
						tmp_p= (rx_data[1]<<4)|(rx_data[2]>>4);
						tmp_v= (rx_data[3]<<4)|(rx_data[4]>>4);
						tmp_t=(rx_data[6]<<4)|(rx_data[7]>>4);
						CurPosition= uint_to_float(tmp_p, P_MIN, P_MAX, 12);
            CurVelocity= uint_to_float(tmp_v, V_MIN, V_MAX, 12);
						CurTorq=uint_to_float(tmp_t, T_MIN, T_MAX, 12);
						ht_motor_date[0].pos=CurPosition;
						ht_motor_date[0].vel=CurVelocity;
						ht_motor_date[0].tor=CurTorq;
						break;
					}
							case 0x02:						
					{
						tmp_p= (rx_data[1]<<4)|(rx_data[2]>>4);
						tmp_v= (rx_data[3]<<4)|(rx_data[4]>>4);
						tmp_t=(rx_data[6]<<4)|(rx_data[7]>>4);
						CurPosition= uint_to_float(tmp_p, P_MIN, P_MAX, 12);
            CurVelocity= uint_to_float(tmp_v, V_MIN, V_MAX, 12);
						CurTorq=uint_to_float(tmp_t, T_MIN, T_MAX, 12);
						ht_motor_date[1].pos=CurPosition;
						ht_motor_date[1].vel=CurVelocity;
						ht_motor_date[1].tor=CurTorq;
						break;
					}
					switch (pRxHeader.Identifier)
			{
					case 0x11:
					{
						dm_motor_fbdata(&motor[MotorYaw], rx_data);
						receive_motor_data(&motor[MotorYaw], rx_data);
						detect_hook(YAW_TOE);
						break;
					}
					case 0x22:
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
					default:
					{
							break;
					}			
				 }
	   }
	 }	
}	