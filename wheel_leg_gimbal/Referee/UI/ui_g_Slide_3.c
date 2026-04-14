//
// Created by RM UI Designer
//

#include "ui_g_Slide_3.h"

#define FRAME_ID 0
#define GROUP_ID 3
#define START_ID 3
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Slide_3;
ui_interface_number_t *ui_g_Slide_X_num = (ui_interface_number_t *)&(ui_g_Slide_3.data[0]);
ui_interface_number_t *ui_g_Slide_Y_num = (ui_interface_number_t *)&(ui_g_Slide_3.data[1]);

void _ui_init_g_Slide_3() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Slide_3.data[i].figure_name[0] = FRAME_ID;
        ui_g_Slide_3.data[i].figure_name[1] = GROUP_ID;
        ui_g_Slide_3.data[i].figure_name[2] = i + START_ID;
        ui_g_Slide_3.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Slide_3.data[i].operate_tpyel = 0;
    }

    ui_g_Slide_X_num->figure_tpye = 6;
    ui_g_Slide_X_num->layer = 3;
    ui_g_Slide_X_num->font_size = 20;
    ui_g_Slide_X_num->start_x = 78;
    ui_g_Slide_X_num->start_y = 801;
    ui_g_Slide_X_num->color = 1;
    ui_g_Slide_X_num->number = 12345;
    ui_g_Slide_X_num->width = 2;

    ui_g_Slide_Y_num->figure_tpye = 6;
    ui_g_Slide_Y_num->layer = 3;
    ui_g_Slide_Y_num->font_size = 20;
    ui_g_Slide_Y_num->start_x = 79;
    ui_g_Slide_Y_num->start_y = 753;
    ui_g_Slide_Y_num->color = 1;
    ui_g_Slide_Y_num->number = 12345;
    ui_g_Slide_Y_num->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Slide_3);
    SEND_MESSAGE((uint8_t *) &ui_g_Slide_3, sizeof(ui_g_Slide_3));
}

void _ui_update_g_Slide_3() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Slide_3.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Slide_3);
    SEND_MESSAGE((uint8_t *) &ui_g_Slide_3, sizeof(ui_g_Slide_3));
}

void _ui_remove_g_Slide_3() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Slide_3.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Slide_3);
    SEND_MESSAGE((uint8_t *) &ui_g_Slide_3, sizeof(ui_g_Slide_3));
}
