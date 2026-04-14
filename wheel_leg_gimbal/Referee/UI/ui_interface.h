#ifndef UI_INTERFACE_H
#define UI_INTERFACE_H

#include <stdio.h>
#include "ui_types.h"
#include "usart.h"
#include "cmsis_os.h"

extern int ui_self_id;
extern const unsigned char CRC8_TAB[256];
extern const uint16_t wCRC_Table[256];

void print_message(const uint8_t* message, int length);

#define SEND_MESSAGE(message, length) HAL_UART_Transmit_IT(&huart10,message, length);osDelay(50);
//#define SEND_MESSAGE(message, length);
void ui_proc_1_frame(ui_1_frame_t *msg);
void ui_proc_2_frame(ui_2_frame_t *msg);
void ui_proc_5_frame(ui_5_frame_t *msg);
void ui_proc_7_frame(ui_7_frame_t *msg);
void ui_proc_string_frame(ui_string_frame_t *msg);

#endif //UI_INTERFACE_H
