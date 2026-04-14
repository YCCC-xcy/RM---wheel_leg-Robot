#include "gimbal_behaviour.h"
#include "pid.h"
#include "user_lib.h"
#include "gimbal_task.h"
#include "communicate_task.h"
#include "bmi088_task.h"
#include "referee_data.h"
extern referee_mappingdata_t referee_mapping_data;//图传链路结构体
static void gimbal_to_control(fp32 *add_angle,gimbal_move_t *rc_to_angle);
extern mini_data_t auto_data;
extern bmi088_real_data_t bmi088_real_data;
static inline float nearest_set(float back, float set);
//死区限制
#define rc_deadline_limit(input, output, dealine)        \
	{                                                    \
		if ((input) > (dealine) || (input) < -(dealine)) \
		{                                                \
			(output) = (input);                          \
		}                                                \
		else                                             \
		{                                                \
			(output) = 0;                                	\
		}                                                \
	}
	

void gimbal_behaviour_control_set(gimbal_mode_e *gimbal_mode,gimbal_mode_e *gimbal_mode_last,gimbal_move_t *behaviour_set)
{
	if(gimbal_mode==NULL||behaviour_set==NULL)
	{
		return;
	}
	uint8_t i=0;
	fp32 err_angle[2]={0.0f,0.0f};
  fp32 add_angle[2]={0.0f,0.0f};
	auto_data_filter_update();
	if(*gimbal_mode==GIMBAL_ENCODER)
	{	
		gimbal_to_control(add_angle,behaviour_set);
		for(i=0;i<2;i++)
		{	
			//当前误差角度			
			err_angle[i] = behaviour_set->gimbal_motor_angle_set[i]-behaviour_set->gimbal_motor_angle_back[i];
			//当前角度+误差角度+新增>最大限位
			if(behaviour_set->gimbal_motor_angle_back[i]+err_angle[i]+add_angle[i]>behaviour_set->gimbal_angle_max[i])
			{
				if(add_angle[i]>0.0f)
				{
					//最大添加角度
					add_angle[i] = behaviour_set->gimbal_angle_max[i]-behaviour_set->gimbal_motor_angle_back[i]-err_angle[i];
				}
			}
			if(behaviour_set->gimbal_motor_angle_back[i]+err_angle[i]+add_angle[i]<behaviour_set->gimbal_angle_min[i])
			{
				if(add_angle[i]<0.0f)
				{
					add_angle[i] = behaviour_set->gimbal_angle_min[i]-behaviour_set->gimbal_motor_angle_back[i]-err_angle[i];
				}
			}
			behaviour_set->gimbal_motor_angle_set[i] +=add_angle[i];
			behaviour_set->gimbal_motor_angle_set[0] = nearest_set(behaviour_set->gimbal_motor_angle_back[0], behaviour_set->gimbal_motor_angle_set[0]);
			
		}
	}
	if(*gimbal_mode==GIMBAL_IMU)
	{	
		gimbal_to_control(add_angle,behaviour_set);
		//当前误差角度			
		err_angle[0] = behaviour_set->gimbal_motor_angle_set[0]-bmi088_real_data.INS_angle[0];
		//当前角度+误差角度+新增>最大限位
		if(bmi088_real_data.INS_angle[0]+err_angle[0]+add_angle[0]>behaviour_set->gimbal_angle_auto_max[0])
		{
			if(add_angle[0]>0.0f)
			{
				//最大添加角度
				add_angle[0] = behaviour_set->gimbal_angle_auto_max[0]-bmi088_real_data.INS_angle[0]-err_angle[0];
			}
			}
			if(bmi088_real_data.INS_angle[0]+err_angle[0]+add_angle[0]<behaviour_set->gimbal_angle_auto_min[0])
			{
				if(add_angle[0]<0.0f)
				{
					add_angle[0] = behaviour_set->gimbal_angle_auto_min[0]-bmi088_real_data.INS_angle[0]-err_angle[0];
				}
			}
		//当前误差角度			
		err_angle[1] = behaviour_set->gimbal_motor_angle_set[1]-bmi088_real_data.INS_angle[2];
		//当前角度+误差角度+新增>最大限位
		if(bmi088_real_data.INS_angle[2]+err_angle[1]+add_angle[1]>behaviour_set->gimbal_angle_auto_max[1])
		{
			if(add_angle[1]>0.0f)
			{
				//最大添加角度
				add_angle[1] = behaviour_set->gimbal_angle_auto_max[1]-bmi088_real_data.INS_angle[2]-err_angle[1];
			}
			}
			if(bmi088_real_data.INS_angle[2]+err_angle[1]+add_angle[1]<behaviour_set->gimbal_angle_auto_min[1])
			{
				if(add_angle[1]<0.0f)
				{
					add_angle[1] = behaviour_set->gimbal_angle_auto_min[1]-bmi088_real_data.INS_angle[2]-err_angle[1];
				}
			}	
			behaviour_set->gimbal_motor_angle_set[0] +=add_angle[0];
			behaviour_set->gimbal_motor_angle_set[1] +=add_angle[1];
			behaviour_set->gimbal_motor_angle_set[0] = nearest_set(bmi088_real_data.INS_angle[0], behaviour_set->gimbal_motor_angle_set[0]);
	}
	if(*gimbal_mode==GIMBAL_AUTO)
	{
		 if(auto_data.auto_yaw_set==0&&auto_data.auto_pitch_set==0)
     {
//         behaviour_set->gimbal_motor_angle_set[0]=bmi088_real_data.INS_angle[0];
//			   behaviour_set->gimbal_motor_angle_set[1]=bmi088_real_data.INS_angle[2];
     }else
		 {
			behaviour_set->gimbal_motor_angle_set[0]= -auto_data.auto_yaw_set*pi_to_360;
			behaviour_set->gimbal_motor_angle_set[0]=limit_angle(behaviour_set->gimbal_motor_angle_set[0],180,-180);

      behaviour_set->gimbal_motor_angle_set[1]=auto_data.auto_pitch_set*pi_to_360;
			behaviour_set->gimbal_motor_angle_set[1]=limit_angle(behaviour_set->gimbal_motor_angle_set[1],30,-30);
     }   	
  }
}

void gimbal_to_control(fp32 *add_angle,gimbal_move_t *rc_to_angle)
{
	int16_t angle_set_yaw=0,angle_set_pitch=0;
	fp32 rc[2]={0.0f};
	if(rc_to_angle->ControlMode==Rc)
	{
		if(rc_to_angle->gimbal_mode==GIMBAL_ENCODER)
		{
		rc_deadline_limit(chassis_data.vx_set,angle_set_yaw,GIMBAL_RC_DEADLINE);	//YAW
		rc_deadline_limit(chassis_data.vy_set,angle_set_pitch,GIMBAL_RC_DEADLINE);	//PITCH	
		
		rc[0] = angle_set_yaw * RC_POS_SET_6020;	
		rc[1] = angle_set_pitch * RC_POS_SET_4310;

		add_angle[0]=fp32_constrain(rc[0],rc_to_angle->gimbal_angle_min[0],rc_to_angle->gimbal_angle_max[0]);
		add_angle[1]=fp32_constrain(rc[1],rc_to_angle->gimbal_angle_min[1],rc_to_angle->gimbal_angle_max[1]);
		}
		if(rc_to_angle->gimbal_mode==GIMBAL_IMU)
		{
		rc_deadline_limit(chassis_data.vx_set,angle_set_yaw,GIMBAL_RC_DEADLINE);	//YAW
		rc_deadline_limit(chassis_data.vy_set,angle_set_pitch,GIMBAL_RC_DEADLINE);	//PITCH	
		
		rc[0] = angle_set_yaw * IMU_POS_SET_6020;	
		rc[1] = angle_set_pitch * IMU_POS_SET_4310;

		add_angle[0]=fp32_constrain(rc[0],rc_to_angle->gimbal_angle_auto_min[0],rc_to_angle->gimbal_angle_auto_max[0]);
		add_angle[1]=fp32_constrain(rc[1],rc_to_angle->gimbal_angle_auto_min[1],rc_to_angle->gimbal_angle_auto_max[1]);
		}
  }
	if(rc_to_angle->ControlMode==Key)
	{
		if(rc_to_angle->gimbal_mode==GIMBAL_ENCODER)
		{
		rc_deadline_limit(referee_mapping_data.new_remote_data.mouse_x,angle_set_yaw,GIMBAL_RC_DEADLINE);	//YAW
		rc_deadline_limit(referee_mapping_data.new_remote_data.mouse_y,angle_set_pitch,GIMBAL_RC_DEADLINE);	//PITCH	
		
		rc[0] = angle_set_yaw   * -0.00050;	
		rc[1] = angle_set_pitch * -0.000016;

		add_angle[0]=fp32_constrain(rc[0],rc_to_angle->gimbal_angle_min[0],rc_to_angle->gimbal_angle_max[0]);
		add_angle[1]=fp32_constrain(rc[1],rc_to_angle->gimbal_angle_min[1],rc_to_angle->gimbal_angle_max[1]);
		}
		if(rc_to_angle->gimbal_mode==GIMBAL_IMU)
		{
		rc_deadline_limit(referee_mapping_data.new_remote_data.mouse_x,angle_set_yaw,GIMBAL_RC_DEADLINE);	//YAW
		rc_deadline_limit(referee_mapping_data.new_remote_data.mouse_y,angle_set_pitch,GIMBAL_RC_DEADLINE);	//PITCH	
		
		rc[0] = angle_set_yaw * KEY_POS_SET_6020;	
		rc[1] = angle_set_pitch * KEY_POS_SET_4310;

		add_angle[0]=fp32_constrain(rc[0],rc_to_angle->gimbal_angle_auto_min[0],rc_to_angle->gimbal_angle_auto_max[0]);
		add_angle[1]=fp32_constrain(rc[1],rc_to_angle->gimbal_angle_auto_min[1],rc_to_angle->gimbal_angle_auto_max[1]);
		}		
			
	}
	if(rc_to_angle->ControlMode==ImageTransfer)
	{
		
		
		
	}
}

static inline float nearest_set(float back, float set)
{
    float d = set - back;
    d = fmodf(d, 360.0f);
    if (d >= 180.0f) d -= 360.0f;
    if (d < -180.0f)  d += 360.0f;
    return back + d;
}

/* ------------------ Auto-target 1st-order Kalman filter ------------------ */
/* Filtered outputs (visible to other modules) */
fp32 filt_auto_yaw = 0.0f;
fp32 filt_auto_pitch = 0.0f;
uint8_t filt_auto_inited = 0;

/* internal filter state (estimate covariances) */
static float filt_auto_yaw_p = 1.0f;
static float filt_auto_pitch_p = 1.0f;

/* tunable process/measurement noise (change if needed) */
#define AUTO_KALMAN_Q_YAW   (1e-6f)
#define AUTO_KALMAN_R_YAW   (1e-3f)
#define AUTO_KALMAN_Q_PITCH (1e-6f)
#define AUTO_KALMAN_R_PITCH (1e-3f)

#define PI_F 3.14159265358979323846f

static float angle_diff(float a, float b)
{
    float d = a - b;
    while (d > PI_F) d -= 2.0f * PI_F;
    while (d < -PI_F) d += 2.0f * PI_F;
    return d;
}

static void kalman_update_1d(float z, float *x, float *p, float q, float r, uint8_t is_angle)
{
    if (!filt_auto_inited)
    {
        *x = z;
        *p = 1.0f;
        return;
    }

    /* prediction (x does not change for simple constant model) */
    *p += q;

    /* innovation */
    float y = is_angle ? angle_diff(z, *x) : (z - *x);
    float K = *p / (*p + r);
    *x = *x + K * y;
    *p = (1.0f - K) * (*p);

    if (is_angle)
    {
        if (*x > PI_F) *x -= 2.0f * PI_F;
        if (*x < -PI_F) *x += 2.0f * PI_F;
    }
}

void auto_data_filter_update(void)
{
    /* update filters from measurements in auto_data */
    kalman_update_1d(auto_data.auto_yaw_set, &filt_auto_yaw, &filt_auto_yaw_p, AUTO_KALMAN_Q_YAW, AUTO_KALMAN_R_YAW, 1);
    kalman_update_1d(auto_data.auto_pitch_set, &filt_auto_pitch, &filt_auto_pitch_p, AUTO_KALMAN_Q_PITCH, AUTO_KALMAN_R_PITCH, 0);

    if (!filt_auto_inited) filt_auto_inited = 1;
}


 float limit_angle(float angle,float limit_max,float limit_min)
{
	if(angle>=limit_max)
		angle=limit_max;
	if(angle<=limit_min)
	  angle=limit_min;
	return angle;
}


