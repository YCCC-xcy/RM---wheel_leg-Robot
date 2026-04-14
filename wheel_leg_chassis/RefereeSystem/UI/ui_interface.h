//
// Created by bismarckkk on 2024/2/17.
//

#ifndef SERIAL_TEST_UI_INTERFACE_H
#define SERIAL_TEST_UI_INTERFACE_H

#include <stdio.h>
#include "ui_types.h"
#include "bsp_uart.h"
#include "main.h"

extern int ui_self_id;
extern const unsigned char CRC8_TAB_UI[256];
extern const uint16_t wCRC_Table_UI[256];
void print_message(const uint8_t* message, int length);

#define SEND_MESSAGE(message, length) Referee_DMA_TX(message, length); \
osDelay(30)

void ui_proc_1_frame(ui_1_frame_t *msg);
void ui_proc_2_frame(ui_2_frame_t *msg);
void ui_proc_5_frame(ui_5_frame_t *msg);
void ui_proc_7_frame(ui_7_frame_t *msg);
void ui_proc_string_frame(ui_string_frame_t *msg);

#endif //SERIAL_TEST_UI_INTERFACE_H
