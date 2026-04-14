#include "vofa_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "chassis_task.h"

const DebugData *pid_debug;

float Vofa_Data[6];

Frame vofa_stuct;
static void vofa_justfloat(UART_HandleTypeDef* huart, float* fdata, uint16_t count);
static void VofaInit(void);


void vofa_task(void const * argument)
{
	#ifndef Vofa_Debug
	vTaskDelete(NULL);
	#endif
	VofaInit();
	while(1)
	{
		pid_debug = get_Debug();
		Vofa_Send(pid_debug->data1,pid_debug->data2,pid_debug->data3,pid_debug->data4,pid_debug->data5,pid_debug->data6);
		osDelay(5);
	}
}


const DebugData* get_gimbal_Debug(void);
const DebugData* get_gimbal_power(void);

void VofaInit(void)
{

	pid_debug = get_Debug();
	vofa_stuct.fdata[0]=0x00;
	vofa_stuct.fdata[1]=0x00;
	vofa_stuct.fdata[2]=0x80;
	vofa_stuct.fdata[3]=0x7f;
	

}

void Vofa_Send(float data1, float data2, float data3, float data4, float data5, float data6)
{
  //数据绑定	
	Vofa_Data[0] = data1;
	Vofa_Data[1] = data2;
	Vofa_Data[2] = data3;
	Vofa_Data[3] = data4;	
	Vofa_Data[4] = data5;
	Vofa_Data[5] = data6;
	//数据发送
	vofa_justfloat(&huart10,Vofa_Data,6);
}


void vofa_justfloat(UART_HandleTypeDef* huart, float* fdata, uint16_t count)
{
	// 最多支持长度为6的float数组
	uint8_t data[40];
	int i = 0;
	for (i=0;i<count*4;i++)
	data[i] = ((uint8_t*)fdata)[i];
	data[i++] = 0;
	data[i++] = 0;
	data[i++] = 0x80;
	data[i++] = 0x7f;
	HAL_UART_Transmit(huart, data, count*4+4, 1000);
}






