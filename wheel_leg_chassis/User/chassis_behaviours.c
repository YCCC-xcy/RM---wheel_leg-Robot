#include "chassis_behaviours.h"
void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode);
static void chassis_small_stool_control(fp32 *v_x,fp32*v_z,chassis_move_t*chassis_move_rc_to_vector);
static void chassis_zero_force_control(fp32 *v_x, fp32 *v_z, chassis_move_t *chassis_move_rc_to_vector);
static void chassis_small_stool_control(fp32 *v_x,fp32*v_z,chassis_move_t*chassis_move_rc_to_vector);
void chassis_behaviour_control_set(fp32 *v_x, fp32 *v_z,chassis_move_t *chassis_move_rc_to_vector);

/**
  * @brief          logical judgement to assign "chassis_behaviour_mode" variable to which mode
  * @param[in]      chassis_move_mode: chassis data
  * @retval         none
  */
/**
  * @brief          通过逻辑判断，赋值"chassis_behaviour_mode"成哪种模式
  * @param[in]      chassis_move_mode: 底盘数据
  * @retval         none
  */
void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode)
{
    if (chassis_move_mode == NULL)
    {
        return;
    }

    /*遥控器设置底盘行为模式*/
	//底盘无力模式
		if ( chassis_move_mode->chassis_mode == CHASSIS_RELAX)
		{
			if(toe_is_error(DBUSTOE)== 0) 
			{
		    chassis_move_mode->chassis_mode= CHASSIS_STOP;
			}		
		} //停止模式
    else if ( chassis_move_mode->chassis_mode  == CHASSIS_STOP )
    {
			//若有设备离线，则底盘模式换为无力模式
			if(toe_is_error(DBUSTOE)== 1) 
			{
				chassis_move_mode->chassis_mode = CHASSIS_RELAX;
			}				 
			else if( switch_is_up(chassis_move_mode->chassis_RC->rc.s[SWITCH_LEFT]) )
			{
			//若遥控器上的开关为朝上，则底盘换为独立模式       
				chassis_move_mode->chassis_mode = CHASSIS_SMALL_STOOL; 
			}
			else if( switch_is_down(chassis_move_mode->chassis_RC->rc.s[SWITCH_LEFT]) )
			{
				//若遥控器上的开关为朝下，则底盘的模式换位跟随模式              
				chassis_move_mode->chassis_mode = CHASSIS_LEG_BALANCE; 
			}	
    }
		
		 else if ( chassis_move_mode->chassis_mode  == CHASSIS_LEG_BALANCE )
    {
					//若有设备离线，则底盘模式换为无力模式
					if(toe_is_error(DBUSTOE)== 1) 
					{
						chassis_move_mode->chassis_mode = CHASSIS_RELAX;
					}
					else if( switch_is_mid(chassis_move_mode->chassis_RC->rc.s[SWITCH_LEFT]) ) 
				 {
					 //若遥控器上的开关在中间，则底盘模式换为停止模式
					 chassis_move_mode->chassis_mode  =  CHASSIS_STOP; 
				 }			
    }
		
		 else if ( chassis_move_mode->chassis_mode  == CHASSIS_SMALL_STOOL )
    {
					//若有设备离线，则底盘模式换为无力模式
					if(toe_is_error(DBUSTOE)== 1) 
					{
						chassis_move_mode->chassis_mode = CHASSIS_RELAX;
					}				 
					else if( switch_is_mid(chassis_move_mode->chassis_RC->rc.s[SWITCH_LEFT]) ) 
				 {
					 //若遥控器上的开关在中间，则底盘模式换为停止模式
					 chassis_move_mode->chassis_mode  =  CHASSIS_STOP; 
				 }			
    }

}

/*-------------------------------   -----------------------*/	
/*                    底盘无力状态机控制                 */	
/*------------------------------------------------------*/

static void chassis_zero_force_control(fp32 *v_x, fp32 *v_z, chassis_move_t *chassis_move_rc_to_vector)
{
    if (v_x == NULL || v_z == NULL || chassis_move_rc_to_vector == NULL)
    {
        return;
    }
		
		//无力是由最终输出给0实现的
    *v_x = 0.0f;
    *v_z = 0.0f;
}

static void chassis_small_stool_control(fp32 *v_x,fp32*v_z,chassis_move_t*chassis_move_rc_to_vector)
{
	  if (v_x == NULL || v_z == NULL || chassis_move_rc_to_vector == NULL)
    {
        return;
    }
		*v_x=(fp32)chassis_move_rc_to_vector->chassis_RC->rc.ch[1]*660/660;
		*v_z=(fp32)chassis_move_rc_to_vector->chassis_RC->rc.ch[2]*200/660;
}

/*------------------------------------------------------*/	
/*                    底盘动作控制行为层                 */	
/*------------------------------------------------------*/	
void chassis_behaviour_control_set(fp32 *v_x, fp32 *v_z,chassis_move_t *chassis_move_rc_to_vector)
{

    if (v_x == NULL || v_z == NULL || chassis_move_rc_to_vector == NULL)
    {
       return;
    }

    if ( chassis_move_rc_to_vector->chassis_mode == CHASSIS_RELAX )
    {
       chassis_zero_force_control(v_x, v_z, chassis_move_rc_to_vector);//无力模式
    }
    else if ( chassis_move_rc_to_vector->chassis_mode == CHASSIS_STOP )
    {
       chassis_zero_force_control(v_x, v_z, chassis_move_rc_to_vector);//无力模式
    }
    else if ( chassis_move_rc_to_vector->chassis_mode == CHASSIS_SMALL_STOOL )
    {
			chassis_small_stool_control(v_x,v_z,chassis_move_rc_to_vector);
    }
//    else if ( chassis_move_rc_to_vector->chassis_mode == CHASSIS_REVOLVE )
//    {
//       chassis_revolve_control(vx_set, vy_set, wz_set, chassis_move_rc_to_vector);
//    }
//    else if ( chassis_move_rc_to_vector->chassis_mode == CHASSIS_ALONE )//遥控器控制
//    {
//       chassis_alone_control(vx_set, vy_set, wz_set, chassis_move_rc_to_vector);
//    }

}

