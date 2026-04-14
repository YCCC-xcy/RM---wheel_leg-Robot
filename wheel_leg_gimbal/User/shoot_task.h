#ifndef __SHOOT_TASK_H
#define __SHOOT_TASK_H

#include "main.h"
#include "pid.h"
#include "dj_motor_ctrl.h"
#include "detect_task.h"
#include "remote_control.h"
#include "vofa_task.h"
#include "shoot_behaviour.h"
#include "communicate_task.h"
#include "gimbal_task.h"

//定义摩擦轮转速（rpm）转化为摩擦轮线速（m/s）
//rpm/60*60*3.1415926*10^-3
#define FRIC_RPM_TO_SPEED_SEN   0.0031416

//任务初始化时间
#define SHOOT_TASK_INIT_TIME    500
extern fp32 angle_target;
extern uint8_t fire_flag_c;
void shoot_control_set(gimbal_move_t *shoot_move_control);
void shoot_moter_pid_all_Init(void);
const DebugData* get_shoot_PID_Debug(void);
void trig_block_detect_single(gimbal_move_t * control_loop,fp32 *angle_set);
void trig_heat_limit(gimbal_move_t * control_loop);
#endif
