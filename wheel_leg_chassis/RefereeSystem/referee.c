#include "referee.h"
#include "usart.h"
#include <stdbool.h>
#include "motor_task.h"


extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern UART_HandleTypeDef huart1;



void referee_init(volatile uint8_t *rx1_buf,volatile  uint8_t *rx2_buf,volatile  uint16_t dma_buf_num,volatile  uint8_t *tx_buf,volatile  uint16_t tx_buf_num)
{
    //使能DMA串口接收
	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
		//使能DMA串口发送
	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);

    //使能空闲中断
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    //失效DMA
	__HAL_DMA_DISABLE(&hdma_usart1_rx);

	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);

	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); 

	while(((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR & DMA_SxCR_EN)
	{
		__HAL_DMA_DISABLE(&hdma_usart1_rx);
	}
	
	__HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->PAR = (uint32_t) & (USART1->RDR);
	//内存缓冲区1
	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->M0AR = (uint32_t)(rx1_buf);
    //内存缓冲区2
	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->M1AR = (uint32_t)(rx2_buf);
    //数据长度
	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->NDTR = dma_buf_num;
	
    //使能双缓冲区
	SET_BIT(((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR, DMA_SxCR_DBM);
    //使能DMA
	__HAL_DMA_ENABLE(&hdma_usart1_rx);
	
	__HAL_DMA_DISABLE(&hdma_usart1_tx);
		
	while(((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->CR & DMA_SxCR_EN)
	{
		__HAL_DMA_DISABLE(&hdma_usart1_tx);
	}

	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->PAR = (uint32_t) & (USART6->RDR);
	
	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->M0AR = (uint32_t)(tx_buf);
	
	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->NDTR = tx_buf_num;
	
	__HAL_DMA_ENABLE(&hdma_usart1_tx);
}


void USART_DMAEx_MultiBuffer_Init(UART_HandleTypeDef *huart,volatile uint8_t *DstAddress,volatile uint8_t *SecondMemAddress,volatile uint16_t DataLength,volatile uint8_t *tx_buf,volatile uint16_t tx_buf_num)
{
	huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

	huart->RxEventType = HAL_UART_RXEVENT_IDLE;

	huart->RxXferSize    = DataLength;

	SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);

	__HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 

	do{
		__HAL_DMA_DISABLE(huart->hdmarx);
	}while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)DstAddress;

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)SecondMemAddress;

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = DataLength;

	SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);

	__HAL_DMA_ENABLE(huart->hdmarx);	

}



//DMA发送一次数据
//void Referee_DMA_TX( uint8_t * data,uint16_t tx_buf_num)
//{
//	__HAL_DMA_DISABLE(&hdma_usart1_tx);
//	
//	while( ((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->CR & DMA_SxCR_EN)
//	{
//		__HAL_DMA_DISABLE(&hdma_usart1_tx);
//	}
//	
//	__HAL_DMA_CLEAR_FLAG(&hdma_usart1_tx, DMA_HISR_TCIF6);
//	
//	
//	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->M0AR = (uint32_t)(data);
//	__HAL_DMA_SET_COUNTER(&hdma_usart1_tx, tx_buf_num);
//		
//	__HAL_DMA_ENABLE(&hdma_usart1_tx);
//}
//void Referee_DMA_TX(uint8_t *data, uint16_t tx_buf_num)
//{
//    if (data == NULL || tx_buf_num == 0) return;

//    // 等待上一次传输完成（加超时）
//    uint32_t timeout = 10000;
//    while (HAL_UART_GetState(&huart1) == HAL_UART_STATE_BUSY_TX)
//    {
//        if (timeout-- == 0) return;
//        osDelay(1);
//    }

//    // 直接调用 HAL 库标准函数，所有寄存器操作由库帮你完成
//    HAL_UART_Transmit_DMA(&huart1, data, tx_buf_num);
//}
void Referee_DMA_TX(uint8_t *data, uint16_t tx_buf_num)
{
    if (data == NULL || tx_buf_num == 0) return;

    // 超时等待：最多等 10ms，超时直接放弃发送
    uint32_t timeout_tick = HAL_GetTick() + 10;
    while (HAL_UART_GetState(&huart1) == HAL_UART_STATE_BUSY_TX)
    {
        if (HAL_GetTick() > timeout_tick)
            return; // 绝不死等
    }

    // 启动 DMA 发送
    if (HAL_UART_Transmit_DMA(&huart1, data, tx_buf_num) != HAL_OK)
        return;

    // 发包间隔：给裁判系统串口消化时间，UI 相关发送必须加
    osDelay(2);
}

