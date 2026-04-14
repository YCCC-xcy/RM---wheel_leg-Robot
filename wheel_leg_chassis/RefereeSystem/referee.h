#ifndef _REFEREE_H_
#define _REFEREE_H_

//#include "struct_typedef.h"
#include "usart.h"


void Referee_DMA_TX( uint8_t * data,uint16_t tx_buf_num);
void referee_init(volatile uint8_t *rx1_buf,volatile  uint8_t *rx2_buf,volatile  uint16_t dma_buf_num,volatile  uint8_t *tx_buf,volatile  uint16_t tx_buf_num);
void USART_DMAEx_MultiBuffer_Init(UART_HandleTypeDef *huart,volatile uint8_t *DstAddress,volatile uint8_t *SecondMemAddress,volatile uint16_t DataLength,volatile uint8_t *tx_buf,volatile uint16_t tx_buf_num);
void USART_RxDMA_DoubleBuffer_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength);


#endif