#include "referee_data.h"
#include "string.h"
#include "crc.h"
#include "usart.h"
#include "detect_task.h"

referee_mappingdata_t referee_mapping_data;
/*************************图传-->控制板**************************/
void Referee_Mapping_Data_Process(uint8_t *data)
{
		//系统帧头指针指向第一个字节
		referee_mapping_data.new_remote_data_point = (new_remote_data_t*)data;
		referee_mapping_data.RS_frame_point = (RS_frame_point_t*)data;


			if(referee_mapping_data.new_remote_data_point->sof_1 ==0xA9)
			{
				if(referee_mapping_data.new_remote_data_point->sof_2 ==0x53)
				{
					memmove(&referee_mapping_data.new_remote_data,data,21);
				}
			}		
			if(referee_mapping_data.RS_frame_point->frame_header.SOF ==0xA5)
			{
				if(Verify_CRC8_Check_Sum(&(referee_mapping_data.RS_frame_point->frame_header.SOF),5) == 1)
				{
						//数据赋值函数
						Referee_Mapping_Data_Receive(&referee_mapping_data.RS_frame_point->data_0);
						
						//获取剩余帧长度
						referee_mapping_data.this_time_rx_len -= (referee_mapping_data.RS_frame_point->frame_header.data_length + 9);
				
						//切换帧头指针
						referee_mapping_data.RS_frame_point = (RS_frame_point_t*)((uint8_t*)referee_mapping_data.RS_frame_point +
					(referee_mapping_data.RS_frame_point->frame_header.data_length + 9));
				}
				
			}	
}

/*************************图传-->控制板**************************/
void Referee_Mapping_Data_Receive(uint8_t *data)
{
	switch (referee_mapping_data.RS_frame_point->cmd_id)
	{
	 case 0x0302:	// 图传链路

	 	break;

	default:
		break;
	}
}





