#include "shoot_behaviour.h"
#include "referee_data.h"
#include "shoot_task.h"
#include "tim.h"
#include "communicate_task.h"
#include "gimbal_task.h"
#include "shoot_task.h"
#include "referee_data.h"
extern referee_mappingdata_t referee_mapping_data;//ͼ����·�ṹ��
extern mini_data_t auto_data;
void shoot_motor_behaviour_set(gimbal_move_t *shoot_behaviour)
{
    static uint16_t shoot_flag = 0;
    static uint8_t shoot_force = 0;
    
    if(shoot_behaviour == NULL)
    {
        return;
    }
    //遥控器掉线就关闭发射结构
  if (chassis_data.rc_err==1&&referee_mapping_data.this_time_rx_len==0)
    {
        //关闭发射结构总控制
        shoot_behaviour->shoot_mode =FIRE_OFF;
        shoot_behaviour->fric_mode = STOP;
        shoot_behaviour->trig_mode = Cease_fire;
    }
    
     if(shoot_behaviour->ControlMode==Rc)
    {
        //摩擦轮控制: 中位和上位时启动
        if(shoot_behaviour->shoot_mode ==FIRE_ON)	
            {	
                if(chassis_data.rc_sr == 1 || chassis_data.rc_sr == 3)
                {
                    shoot_behaviour->fric_mode = START;	
                }
                else
                {
                    shoot_behaviour->fric_mode = STOP;	
                }
            }	
            else
            {
                shoot_behaviour->fric_mode = STOP;	
            }
            
        // 拨弹盘控制: 只有上位(rc_sr == 1)时才允许开火
        if(shoot_behaviour->shoot_mode ==FIRE_ON && shoot_behaviour->fric_mode == START)
        {
            if(shoot_behaviour->gimbal_mode==GIMBAL_AUTO)
            {
                // ✅ 自瞄模式: 只有上位(rc_sr == 1)且视觉给出开火指令才发弹
                if(chassis_data.rc_sr == 1 && auto_data.auto_fireFlag == 1)
                {
                    shoot_behaviour->trig_mode = Serial_fire;
                }
                else
                { 
                    shoot_behaviour->trig_mode = Cease_fire;
                }
            }
            else if(shoot_behaviour->gimbal_mode==GIMBAL_IMU)
            {
                // ✅ IMU模式下不发弹
                shoot_behaviour->trig_mode = Cease_fire;
            }
            else
            {
                shoot_behaviour->trig_mode = Cease_fire;
            }
        }
        else
        {
            shoot_behaviour->trig_mode = Cease_fire;
        }
        
        //灭火
        if(shoot_behaviour->shoot_mode ==FIRE_OFF)
        {
            shoot_behaviour->fric_mode = STOP;
            shoot_behaviour->trig_mode = Cease_fire;
            shoot_flag = 0;
        }
    }
    
    
    if(shoot_behaviour->ControlMode==Key)
  {
        if(shoot_behaviour->shoot_mode ==FIRE_ON)	
                {	
                    if(fire_mode==1)
                    shoot_behaviour->fric_mode = START;	
                }	
                else
                {
                    shoot_behaviour->fric_mode = STOP;	
                }
            if( shoot_behaviour->shoot_mode ==FIRE_ON && shoot_behaviour->fric_mode == START )
            {
                if(shoot_behaviour->gimbal_mode!=GIMBAL_AUTO)
                {
                  if(referee_mapping_data.new_remote_data.mouse_left==1)
                    shoot_behaviour->trig_mode = Serial_fire;
                    else
                    shoot_behaviour->trig_mode = Cease_fire;
              }else
              {
                    if(auto_data.auto_fireFlag==1&&referee_mapping_data.new_remote_data.mouse_left==1)
                    {
                        shoot_behaviour->trig_mode = Serial_fire;
                    }
                    else
                    { 
                        shoot_behaviour->trig_mode = Cease_fire;
                    }	
              }
            if(shoot_behaviour->shoot_mode ==FIRE_OFF)
            {
                shoot_behaviour->fric_mode = STOP;
                shoot_behaviour->trig_mode = Cease_fire;
            }
       }
  }
    //状态赋值
    shoot_behaviour->trig_mode_last = shoot_behaviour->trig_mode;
    shoot_behaviour->fric_mode_last = shoot_behaviour->fric_mode;
    shoot_behaviour->shoot_mode_last = shoot_behaviour->shoot_mode;
}


