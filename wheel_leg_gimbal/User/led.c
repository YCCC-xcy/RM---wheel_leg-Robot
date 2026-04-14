#include "led.h"
#include "freertos.h"
#include "cmsis_os.h"
#include "gimbal_task.h"
#define WS2812_LowLevel    0xC0     // 0Ты
#define WS2812_HighLevel   0xF0     // 1Ты

uint8_t r = 1;
uint8_t g = 1;
uint8_t b = 1;
extern uint8_t Init_flag;
extern gimbal_move_t gimbal_move;
void led_task(void const * argument)
{
	while(1)
	{
		if(Init_flag==0x00)
		{
    r=100;
		g=0;
		b=0;
		WS2812_Ctrl(r, g, b);
		}
    if(Init_flag==0x01)
		{
    r=0;
		g=100;
		b=0;
		WS2812_Ctrl(r, g, b);
		}
		if(gimbal_move.gimbal_rc->rc_lost==1)
		{
    r=0;
		g=0;
		b=100;
		WS2812_Ctrl(r, g, b);
		}
    osDelay(10);
	}
}



void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t txbuf[24];
    uint8_t res = 0;
    for (int i = 0; i < 8; i++)
    {
        txbuf[7-i]  = (((g>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
        txbuf[15-i] = (((r>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
        txbuf[23-i] = (((b>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
    }
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, &res, 0, 0xFFFF);
    while (WS2812_SPI_UNIT.State != HAL_SPI_STATE_READY);
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, txbuf, 24, 0xFFFF);
    for (int i = 0; i < 100; i++)
    {
        HAL_SPI_Transmit(&WS2812_SPI_UNIT, &res, 1, 0xFFFF);
    }
}


