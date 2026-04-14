//
// Created by RM UI Designer
//

#include "ui_g_eye_n_1.h"

#define FRAME_ID 0
#define GROUP_ID 2
#define START_ID 1
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_eye_n_1;
ui_interface_number_t *ui_g_eye_n_Angle_t = (ui_interface_number_t *)&(ui_g_eye_n_1.data[0]);

void _ui_init_g_eye_n_1() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_eye_n_1.data[i].figure_name[0] = FRAME_ID;
        ui_g_eye_n_1.data[i].figure_name[1] = GROUP_ID;
        ui_g_eye_n_1.data[i].figure_name[2] = i + START_ID;
        ui_g_eye_n_1.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_eye_n_1.data[i].operate_tpyel = 0;
    }

    ui_g_eye_n_Angle_t->figure_tpye = 6;
    ui_g_eye_n_Angle_t->layer = 2;
    ui_g_eye_n_Angle_t->font_size = 20;
    ui_g_eye_n_Angle_t->start_x = 110;
    ui_g_eye_n_Angle_t->start_y = 849;
    ui_g_eye_n_Angle_t->color = 6;
    ui_g_eye_n_Angle_t->number = 12;
    ui_g_eye_n_Angle_t->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_eye_n_1);
    SEND_MESSAGE((uint8_t *) &ui_g_eye_n_1, sizeof(ui_g_eye_n_1));
}

void _ui_update_g_eye_n_1() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_eye_n_1.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_eye_n_1);
    SEND_MESSAGE((uint8_t *) &ui_g_eye_n_1, sizeof(ui_g_eye_n_1));
}

void _ui_remove_g_eye_n_1() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_eye_n_1.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_eye_n_1);
    SEND_MESSAGE((uint8_t *) &ui_g_eye_n_1, sizeof(ui_g_eye_n_1));
}
