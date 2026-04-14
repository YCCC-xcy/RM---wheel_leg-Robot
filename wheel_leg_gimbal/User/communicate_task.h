#ifndef COMMUNICATE_TASK_H
#define COMMUNICATE_TASK_H

#include "main.h"
#include "struct_typedef.h"

#define Heading	0xFF//'I'
#define Tail		0x0D//'O'

typedef struct
{
	uint16_t shoot_heat;
	uint16_t shoot_heat_limit;
	uint16_t shooter_cooling_rate;
	fp32 vx_set;
	fp32 vy_set;
	uint8_t rc_sr;
	uint8_t rc_err;
}chassis_data_t;


typedef struct
{
	uint8_t heading;
	uint8_t tailing;
	uint8_t auto_fireFlag;
	fp32 auto_pitch_set;
	fp32 auto_yaw_set;
	fp32 distance;
    /* 视觉发送的期望速度与加速度（弧度/秒, 弧度/秒^2）*/
    fp32 auto_yaw_vel;
    fp32 auto_yaw_acc;
    fp32 auto_pitch_vel;
    fp32 auto_pitch_acc;
}mini_data_t;


/// 便于串口/USB 传输按固定布局解析
typedef struct __attribute__((packed))
{
  uint8_t head[2];       // 帧头 "SP"
  uint8_t mode;          // 模式号
  float q[4];            // 四元数 w,x,y,z
  float omega[3]; //vx vy vz ;
  float alpha[3]; //ax ay az ;
  float yaw;             // 偏航（rad）
  float yaw_vel;         // 偏航角速度
  float pitch;           // 俯仰（rad）
  float pitch_vel;       // 俯仰角速度
  float bullet_speed;    // 子弹速度（m/s）
  uint16_t bullet_count; // 弹计数
  uint16_t crc16;        // CRC16 校验（放在结构体末尾）
} GimbalToVision_t;

// 视觉端发送给云台的数据结构
typedef struct __attribute__((packed))
{
  uint8_t head[2];    // 帧头 "SP"
  uint8_t mode;       // 模式号
  float yaw;          // 偏航（rad）
  float yaw_vel;      // 偏航角速度
  float yaw_acc;      // 偏航角加速度
  float pitch;        // 俯仰（rad）
  float pitch_vel;    // 俯仰角速度
  float pitch_acc;    // 俯仰角加速度
  uint16_t crc16;     // CRC16 校验（放在结构体末尾）
} VisionToGimbal_t;



typedef enum
{
	NORMAL = 0,
	BIG = 4,
	SMALL = 2,
}Aimbot_Mode_e;

//小符红是2
//大符红是3
//小符蓝是4
//大符蓝是5
typedef enum
{
	BLUE = 1,
	RED	 = 0,
}EnemyColor_e;

typedef union
{
	uint8_t key_communicate;
	struct
	{
		uint8_t w:1;
		uint8_t a:1;
		uint8_t s:1;
		uint8_t d:1; 
		uint8_t q:1;
		uint8_t e:1;
		uint8_t z:1;
		uint8_t gimbal_mode:1;
	}key_boot;
}key_buf_t;
const mini_data_t* get_mini_data_point(void);
extern mini_data_t auto_data;
extern uint8_t myUsbRxData[];

#define CHASSIS_X_CHANNEL	2
#define CHASSIS_Y_CHANNEL 3
#define CHASSIS_Z_CHANNEL 4

#define GIMBAL_ID 0x214
//typedef struct
//{
//	fp32 bullet_speed;
//	fp32 shoot_cooling_heat;
//}chassis_data_t;

extern EnemyColor_e EnemyColor;
extern chassis_data_t chassis_data;
void key_control(void);
extern uint8_t fire_mode;
void recover_motor(void);
void get_chassis_data(chassis_data_t *chassis_data,uint8_t *buf);

#endif
