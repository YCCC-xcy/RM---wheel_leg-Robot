/*
 * @Description: 
 * @Author: Ali.
 * @Date: 2025-09-27 18:15:08
 * @LastEditTime: 2025-10-03 15:29:48
 * @LastEditors: Ali.
 */
// /*
//  * @Description: 
//  * @Author: Ali.
//  * @Date: 2025-09-27 18:15:08
//  * @LastEditTime: 2025-09-30 20:51:43
//  * @LastEditors: Ali.
//  */
// #ifndef BSP_UART_H
// #define BSP_UART_H
// #include "struct_typedef.h"

// extern void RC_unable(void);
// extern void RC_restart(uint16_t dma_buf_num);

// #endif


//*****************************************WangCaofan************************************************************************* */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.h
  * @brief          : The header file of bsp_can.h 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to extern the functions and structure
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

/* Include------------------------------------------------------------------*/
#include "stm32h7xx.h"

extern void BSP_USART_Init(void);
	   		 
extern void USART_Vofa_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3);
#endif
	
	
	