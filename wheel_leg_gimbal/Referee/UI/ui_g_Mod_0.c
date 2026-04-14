//
// Created by RM UI Designer
//

#include "ui_g_Mod_0.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 1
#define START_ID 0

ui_string_frame_t ui_g_Mod_0;

ui_interface_string_t* ui_g_Mod_Mod_t = &ui_g_Mod_0.option;

void _ui_init_g_Mod_0() {
    ui_g_Mod_0.option.figure_name[0] = FRAME_ID;
    ui_g_Mod_0.option.figure_name[1] = GROUP_ID;
    ui_g_Mod_0.option.figure_name[2] = START_ID;
    ui_g_Mod_0.option.operate_tpyel = 1;
    ui_g_Mod_0.option.figure_tpye = 7;
    ui_g_Mod_0.option.layer = 1;
    ui_g_Mod_0.option.font_size = 20;
    ui_g_Mod_0.option.start_x = 34;
    ui_g_Mod_0.option.start_y = 889;
    ui_g_Mod_0.option.color = 3;
    ui_g_Mod_0.option.str_length = 3;
    ui_g_Mod_0.option.width = 2;
    strcpy(ui_g_Mod_Mod_t->string, "Mod");

    ui_proc_string_frame(&ui_g_Mod_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Mod_0, sizeof(ui_g_Mod_0));
}

void _ui_update_g_Mod_0() {
    ui_g_Mod_0.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_Mod_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Mod_0, sizeof(ui_g_Mod_0));
}

void _ui_remove_g_Mod_0() {
    ui_g_Mod_0.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_Mod_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Mod_0, sizeof(ui_g_Mod_0));
}
