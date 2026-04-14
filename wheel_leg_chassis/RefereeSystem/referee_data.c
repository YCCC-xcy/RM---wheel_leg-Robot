#include "referee_data.h"
#include "string.h"
#include "crc.h"
#include "usart.h"
#include "detect_task.h"
#include "referee.h"


void Referee_Data_Process(volatile uint8_t *data);
void Referee_Data_Receive(uint8_t *data);


/*------------------------------------------------------*/
/*                       裁判系统结构体变量             */
/*------------------------------------------------------*/
Referee_System_t  Referee_System;

/*------------------------------------------------------*/
/*                       裁判系统接收初始化             */
/*------------------------------------------------------*/
void Referee_Sys_Init(void)
{
    referee_init(Referee_System.RS_rx_buf[0], Referee_System.RS_rx_buf[1], RS_RX_BUF_NUM, Referee_System.RS_tx_buf, RS_TX_BUF_NUM);	
}



/*------------------------------------------------------*/	
/*                       获取裁判系统数据结构           */	
/*------------------------------------------------------*/	

const Referee_System_t *get_referee_data_point(void)
{
    return &Referee_System;
}


/*------------------------------------------------------*/	
/*                         裁判系统串口中断             */	
/*------------------------------------------------------*/	

/*************************主控-->控制板**************************/
//void USER_USART1_RxHandler(UART_HandleTypeDef *huart)
//{ 

//	if ((((DMA_Stream_TypeDef *)huart1.hdmarx->Instance)->CR & DMA_SxCR_CT) == RESET)
//	{
//		__HAL_DMA_DISABLE(huart1.hdmarx);
//		Referee_System.this_time_rx_len = RS_RX_BUF_NUM - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
//		__HAL_DMA_SET_COUNTER(huart1.hdmarx, RS_RX_BUF_NUM);
//		((DMA_Stream_TypeDef *)huart1.hdmarx->Instance)->CR |= DMA_SxCR_CT;
//		__HAL_DMA_ENABLE(huart1.hdmarx);
//		
//		Referee_Data_Process(Referee_System.RS_rx_buf[0]);
////		DetectHook(REFEREE_TOE);
//	}
//	else
//	{
//		__HAL_DMA_DISABLE(huart1.hdmarx);
//		Referee_System.this_time_rx_len = RS_RX_BUF_NUM - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
//		__HAL_DMA_SET_COUNTER(huart1.hdmarx, RS_RX_BUF_NUM);
//		((DMA_Stream_TypeDef *)huart1.hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
//		__HAL_DMA_ENABLE(huart1.hdmarx);
//		
//		Referee_Data_Process(Referee_System.RS_rx_buf[1]);
////		DetectHook(REFEREE_TOE);
//	}
//}




/*------------------------------------------------------*/	
/*                   裁判系统帧数据处理函数             */	
/*------------------------------------------------------*/	

/*************************主控-->控制板**************************/
void Referee_Data_Process(volatile uint8_t *data)
{
	//系统帧头指针指向第一个字节
	Referee_System.RS_frame_point = (RS_frame_point_t*)data;
	
		if(Referee_System.RS_frame_point->frame_header.SOF ==0xA5)
		{
			if(Verify_CRC8_Check_Sum(&(Referee_System.RS_frame_point->frame_header.SOF),5) == 1)
			{
                 //数据赋值函数
			     Referee_Data_Receive(&Referee_System.RS_frame_point->data_0);
			     
		         //获取剩余帧长度
			     Referee_System.this_time_rx_len -= (Referee_System.RS_frame_point->frame_header.data_length + 9);
			
			     //切换帧头指针
			     Referee_System.RS_frame_point = (RS_frame_point_t*)((uint8_t*)Referee_System.RS_frame_point +
				(Referee_System.RS_frame_point->frame_header.data_length + 9));
			}
		}
}


/*------------------------------------------------------*/	
/*                       数据赋值函数                   */	
/*------------------------------------------------------*/

/*************************主控-->控制板**************************/
void Referee_Data_Receive(uint8_t *data)
{
	switch(Referee_System.RS_frame_point->cmd_id)
	{
		case 0x0001:
		  memmove(&Referee_System.ext_game_status ,data, 11);
		  break;

		case 0x0002:
		  memmove(&Referee_System.ext_game_result ,data, 1);
		  break;
		
		case 0x0003:
		  memmove(&Referee_System.ext_game_robot_HP, data, 16);	
		  break;

		case 0x0101:
		  memmove(&Referee_System.ext_event_data ,data, 4);
		  break;
		
		case 0x0104:
		  memmove(&Referee_System.ext_referee_warning ,data, 3);
		  break;
		
		case 0x0105:
		  memmove(&Referee_System.ext_dart_info ,data, 3);
		  break;
		
		case 0x0201:
		  memmove(&Referee_System.ext_robot_status ,data,13);
		  break;
			
		case 0x0202:
		  memmove(&Referee_System.ext_power_heat_data ,data,14);
		  break;
		
		case 0x0203:
		  memmove(&Referee_System.ext_robot_pos ,data,16);
		  break;
		
		case 0x0204:
		  memmove(&Referee_System.ext_buff ,data,8);
		  break;	
		case 0x0206:
		  memmove(&Referee_System.ext_hurt_data ,data,1);
		  break;
		
		case 0x0207:
		  memmove(&Referee_System.ext_shoot_data ,data,7);
		  break;

		case 0x0208:
		  memmove(&Referee_System.ext_projectile_allowance ,data,6);
		  break;
		
		case 0x0209:
		  memmove(&Referee_System.ext_rfid_status ,data,5);
		  break;
		
		case 0x020A:
		  memmove(&Referee_System.ext_dart_client_cmd ,data,6);
		  break;

		case 0x020B:
		  memmove(&Referee_System.ext_ground_robot_position ,data,40);
		  break;	
		
		case 0x020C:
		  memmove(&Referee_System.ext_radar_mark_data ,data,2);
		  break;
		
		case 0x020D:
		  memmove(&Referee_System.ext_sentry_info ,data,6);
		  break;
		case 0x020E:
		  memmove(&Referee_System.ext_radar_info ,data,1);
		  break;	
		case 0x0303:
		  memmove(&Referee_System.map_command ,data,15);
		  break;	
		case 0x0305:
		  memmove(&Referee_System.map_robot_data ,data,24);
		  break;			
		case 0x0301:
		  Referee_0x0301Data_Receive(data);
		  break;
		

		default: break;
		  
	} 
}

/*------------------------------------------------------*/	
/*             数据赋值函数(0x0301数据)                  */	
/*------------------------------------------------------*/

void Referee_0x0301Data_Receive(uint8_t *data)
{
	//数据段帧头指向数据段第一个字节
   	Referee_System.Data_frame_point = (Data_frame_point_t*)data;
	
	//判断接收者ID是否自己
	if( (Referee_System.Data_frame_point->receiver_ID == Hero_R) || (Referee_System.Data_frame_point->receiver_ID == Hero_B))
	{   
	    switch(Referee_System.Data_frame_point->data_cmd_id)
		{
			
			default: break;
		}
	}
}


//获得机器人id
uint8_t get_robot_id(void)
{
    return Referee_System.ext_robot_status.robot_id;
}

