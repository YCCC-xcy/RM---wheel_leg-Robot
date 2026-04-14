//
// Created by RM UI Designer
//

#ifndef UI_H
#define UI_H
#ifdef __cplusplus
extern "C" {
#endif

#include "ui_interface.h"

#include "ui_g_Pump_0.h"
#include "ui_g_Pump_1.h"
#include "ui_g_Pump_2.h"

#define ui_init_g_Pump() \
_ui_init_g_Pump_0(); \
_ui_init_g_Pump_1(); \
_ui_init_g_Pump_2()

#define ui_update_g_Pump() \
_ui_update_g_Pump_0(); \
_ui_update_g_Pump_1(); \
_ui_update_g_Pump_2()

#define ui_remove_g_Pump() \
_ui_remove_g_Pump_0(); \
_ui_remove_g_Pump_1(); \
_ui_remove_g_Pump_2()
    

#include "ui_g_Mod_0.h"

#define ui_init_g_Mod() \
_ui_init_g_Mod_0()

#define ui_update_g_Mod() \
_ui_update_g_Mod_0()

#define ui_remove_g_Mod() \
_ui_remove_g_Mod_0()
    

#include "ui_g_eye_n_0.h"
#include "ui_g_eye_n_1.h"

#define ui_init_g_eye_n() \
_ui_init_g_eye_n_0(); \
_ui_init_g_eye_n_1()

#define ui_update_g_eye_n() \
_ui_update_g_eye_n_0(); \
_ui_update_g_eye_n_1()

#define ui_remove_g_eye_n() \
_ui_remove_g_eye_n_0(); \
_ui_remove_g_eye_n_1()
    

#include "ui_g_Slide_0.h"
#include "ui_g_Slide_1.h"
#include "ui_g_Slide_2.h"
#include "ui_g_Slide_3.h"

#define ui_init_g_Slide() \
_ui_init_g_Slide_0(); \
_ui_init_g_Slide_1(); \
_ui_init_g_Slide_2(); \
_ui_init_g_Slide_3()

#define ui_update_g_Slide() \
_ui_update_g_Slide_0(); \
_ui_update_g_Slide_1(); \
_ui_update_g_Slide_2(); \
_ui_update_g_Slide_3()

#define ui_remove_g_Slide() \
_ui_remove_g_Slide_0(); \
_ui_remove_g_Slide_1(); \
_ui_remove_g_Slide_2(); \
_ui_remove_g_Slide_3()
    

#include "ui_g_Ungroup_0.h"

#define ui_init_g_Ungroup() \
_ui_init_g_Ungroup_0()

#define ui_update_g_Ungroup() \
_ui_update_g_Ungroup_0()

#define ui_remove_g_Ungroup() \
_ui_remove_g_Ungroup_0()
    


#ifdef __cplusplus
}
#endif

#endif //UI_H
