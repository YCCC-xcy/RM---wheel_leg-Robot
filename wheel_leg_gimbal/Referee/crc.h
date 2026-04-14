#ifndef _CRC_H_
#define _CRC_H_

#include "main.h"
#include "stm32h7xx.h"


unsigned char Get_CRC8_Check_Sum(unsigned char *pchMessage,unsigned int dwLength,unsigned char ucCRC8);

unsigned int Verify_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength);

void Append_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength);

uint16_t Get_CRC16_Check_Sum(uint8_t *pchMessage,uint32_t dwLength,uint16_t wCRC);

uint32_t Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

void Append_CRC16_Check_Sum(uint8_t * pchMessage,uint32_t dwLength);

uint16_t get_crc16(const uint8_t *data, uint32_t len);
uint8_t check_crc16(const uint8_t *data, uint32_t len);

#endif

