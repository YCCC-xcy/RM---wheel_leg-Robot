#ifndef _REFREE_DATA_H
#define _REFREE_DATA_H


#include "main.h"
#include "cmsis_os.h"
#include "usart.h"
//#include "struct_typedef.h"
#include "bsp_uart.h"
#include "user_lib.h"


//定义接收发送BUFFER数据长度
#define RS_RX_BUF_NUM  512u
#define RS_TX_BUF_NUM  128u


#define HERO


//// 定义各个比特位的位置
#define CONFIRM_RESURRECTION_BIT          (0)
#define CONFIRM_IMMEDIATE_RESURRECTION_BIT (1)
#define EXCHANGE_AMMO_VALUE_BITS         (2)
#define REMOTE_AMMO_EXCHANGE_REQUEST_COUNT_BITS (13)
#define REMOTE_HEALTH_EXCHANGE_REQUEST_COUNT_BITS (17)


//每个设备ID号枚举
typedef enum
{
	Hero_R         = 1,
	Engineer_R     = 2,
	Standard_1_R   = 3,
	Standard_2_R   = 4,
	Standard_3_R   = 5,
	Aerial_R       = 6,	//空中
	Sentry_R       = 7,	//哨兵
	Darts_R		   = 8,	//飞镖
	Radar_R		   = 9,	//雷达
	

	Hero_B         = 101,
	Engineer_B     = 102,
	Standard_1_B   = 103,
	Standard_2_B   = 104,
	Standard_3_B   = 105,
	Aerial_B       = 106,
	Sentry_B       = 107,
	Darts_B		   = 108,	
	Radar_B		   = 109,	

	Hero_R_Client         = 0x0101,
	Engineer_R_Client     = 0x0102,
	Standard_1_R_Client   = 0x0103,
	Standard_2_R_Client   = 0x0104,
	Standard_3_R_Client   = 0x0105,
	Aerial_R_Client       = 0x0106,

	Hero_B_Client         = 0x0165,
	Engineer_B_Client     = 0x0166,
	Standard_1_B_Client   = 0x0167,
	Standard_2_B_Client   = 0x0168,
	Standard_3_B_Client   = 0x0169,
	referee_system_server = 0x8080,//裁判系统服务器
	
}device_ID_n; 



//判断客户端
#ifdef HERO
#define MY_Client_ADD	0
#endif

#ifdef ENGIN
#define MY_Client_ADD	1
#endif

#ifdef STAND_3
#define MY_Client_ADD 	2
#endif

#ifdef STAND_4
#define MY_Client_ADD 	3
#endif

#ifdef STAND_5
#define MY_Client_ADD	4
#endif

#ifdef AERIAL
#define MY_Client_ADD	5
#endif


typedef enum
{
	NO_POWER =0,
	ONE_POWER,
	TWO_POWER,
	THREE_POWER,
	FOUR_POWER,
	FIVE_POWER,
	
}SuperPowerUI_n;



#pragma pack(push,1)


///*----------------------裁判系统数据结构体声明----------------------*/
typedef struct __attribute__((packed))//比赛状态数据：0x0001。发送频率：1Hz，发送范围：所有机器人。
{ 
  uint8_t game_type : 4; //1：超级对抗赛 2：高校单项赛 3：人工智能挑战赛 4：联盟赛3V3 5：联盟赛1V1
  uint8_t game_progress : 4; // 2：高校单项赛 3：人工智能挑战赛 4：联盟赛3V3
  uint16_t stage_remain_time; 
  uint64_t SyncTimeStamp; 
}ext_game_status_t; 	//比赛类型

typedef struct //比赛结果数据：0x0002。发送频率：比赛结束后发送，发送范围：所有机器人。
{
	uint8_t winner;//0 平局 1 红方胜利 2 蓝方胜利
	
} ext_game_result_t;

typedef struct __attribute__((packed)) //机器人血量数据：0x0003。发送频率：1Hz，发送范围：所有机器人。
{  
uint16_t ally_1_robot_HP; //己方1号英雄机器人血量 
uint16_t ally_2_robot_HP; //己方2号工程机器人血量  
uint16_t ally_3_robot_HP; //己方3号步兵机器人血量  
uint16_t ally_4_robot_HP; //己方4号步兵机器人血量  
uint16_t reserved_HP;  	  //保留位 
uint16_t ally_7_robot_HP; //己方7号哨兵机器人血量   
uint16_t ally_outpost_HP; //己方前哨站血量 
uint16_t ally_base_HP; 	  //己方基地血量  
}ext_game_robot_HP_t; 
		
typedef struct __attribute__((packed)) //场地事件数据：0x0101。发送频率：1Hz周期发送，发送范围：己方机器人。
{
	//值为0：未占领/激活；1：已占领/激活
    //己方补给区状态;
	uint32_t blood_station1 : 1;//己方与资源区区不重叠的补给区占
	uint32_t blood_station2 : 1;//己方与资源区重叠的补给区占领状态
	uint32_t blood_station3 : 1;//己方补给区的占领状态，1 为已占领（仅 RMUL 适用） 
	
    //己方能量机关状态：
     //0为未激活，1 为已激活，2 为正在激活 
	uint32_t small_buff_state : 2;
	uint32_t big_buff_state   : 2;
	
	//高地占领状态：		
	uint32_t central_highland: 2;//中央高地  1为被己方占领，2 为被对方占领 
	uint32_t trapezoidal_highland: 2;//梯形高地 	1为己占领
	
	//对方飞镖状态
	uint32_t opponent_dart_hit_time:9;//对方飞镖最后一次击中的时间（0-420，开局默认为 0）
	uint32_t opponent_dart_hit_objective:3;//最后一次击中目标1 为击中前哨站，2 为击中基地固定目标，3 为击中基地随机固定目标，4 为击中基地随机移动目标，5为击中基地末端移动目标
	
	//中心增益点状态
	uint32_t central_gain_point_state:2;//0 为未被占领，1 为被己方占领，2 为被对方占领，3 为被双方占领。（仅 RMUL 适用） 
	//己方堡垒增益点状态
	uint32_t fortress_state:2;//0 为未被占领，1 为被己方占领，2 为被对方占领，3 为被双方占领
	//己方前哨站增益点占领状态
	uint32_t outpost_state:2;//0 为未被占领，1 为被己方占领，2 为被对方占领
	//己方基地增益点占领状态
	uint32_t base_sate:1;//1 为已占领 
	uint32_t reserved_event:2;//保留位 
	
} ext_event_data_t;	

typedef struct //裁判警告信息：cmd_id (0x0104)。发送频率：警告发生后发送，发送范围：己方机器人。
{
	//警告等级
	uint8_t level; //1：双方黄牌 2：黄牌 3：红牌 4：判负
	
	/*己方最后一次受到判罚的违规机器人ID。（如红1机器人ID为1，蓝1机器人ID为101） 
	判负和双方黄牌时，该值为0 */
	uint8_t foul_robot_id;
    uint8_t count; //己方最后一次受到判罚的违规机器人对应判罚等级的违规次数。（开局默认为0。） 
}ext_referee_warning_t; 
	
	

typedef struct //飞镖发射信息：cmd_id (0x0105)。发送频率：1Hz周期发送，发送范围：己方机器人。
{
  uint8_t dart_remaining_time; //己方飞镖发射剩余时间，单位：秒 
	/*
? bit 0-2： 
最近一次己方飞镖击中的目标，开局默认为 0，1 为击中前哨站，2 为击
中基地固定目标，3 为击中基地随机固定目标，4 为击中基地随机移动目
标，5为击中基地末端移动目标 
? bit 3-5: 
对方最近被击中的目标累计被击中计次数，开局默认为0，至多为4 
? bit 6-8： 
飞镖此时选定的击打目标，开局默认或未选定/选定前哨站时为 0，选中基
地固定目标为 1，选中基地随机固定目标为 2，选中基地随机移动目标为 
3，选中基地末端移动目标为4 
? bit 9-15：保留 	*/
  uint16_t dart_info; 
}ext_dart_info_t; 
	
	

typedef struct //比赛机器人状态：0x0201。发送频率：10Hz，发送范围：单一机器人。
{
	/*机器人 ID：
	1：红方英雄机器人；
	2：红方工程机器人；
	3/4/5：红方步兵机器人；
	6：红方空中机器人；
	7：红方哨兵机器人；
	8：红方飞镖机器人；
	9：红方雷达站；
	101：蓝方英雄机器人；
	102：蓝方工程机器人；
	103/104/105：蓝方步兵机器人；
	106：蓝方空中机器人；
	107：蓝方哨兵机器人。
	108：蓝方飞镖机器人；
	109：蓝方雷达站。*/
  uint8_t robot_id; 
  uint8_t robot_level; 
  uint16_t current_HP;  
  uint16_t maximum_HP; 
	
  uint16_t shooter_cooling_rate; //枪口热量每秒冷却值
  uint16_t shooter_cooling_limit;  	//枪口热量限制
  uint16_t chassis_power_limit;  				//底盘功率上限
  uint8_t power_management_gimbal_output : 1; //0为无输出，1为 24V输出 
  uint8_t power_management_chassis_output : 1;  
  uint8_t power_management_shooter_output : 1; 

	
}ext_robot_status_t; 
//	
typedef struct __attribute__((packed)) //实时功率热量数据：0x0202。发送频率：50Hz，发送范围：单一机器人。
{ 
  uint16_t reserved; 
  uint16_t reserved_2; 
  float reserved_3; 
  uint16_t buffer_energy; //缓冲能量（单位：J） 
  uint16_t shooter_17mm_1_barrel_heat; //第1个17mm发射机构的射击热量 
  uint16_t shooter_42mm_barrel_heat; //42mm发射机构的射击热量
}ext_power_heat_data_t; 

typedef struct __attribute__((packed))  //机器人位置：0x0203。发送频率：10Hz，发送范围：单一机器人。
{ 
  float x; 
  float y; 
  float angle; //本机器人测速模块的朝向，单位：度。正北为0度 
}ext_robot_pos_t; 

typedef struct __attribute__((packed))  //机器人增益：0x0204。发送频率：1Hz周期发送，发送范围：单一机器人。
{ 
  uint8_t recovery_buff;  //回血增益（百分比，值为10表示每秒恢复血量上限的10%） 
  uint16_t cooling_buff;  //机器人射击热量冷却增益具体值（直接值，值为x表示热量冷却增加x/s） 
  uint8_t defence_buff;  //防御增益,百分比
  uint8_t vulnerability_buff; //负防御增益,百分比
  uint16_t attack_buff; //攻击增益,百分比
	/*机器人剩余能量值反馈，以 16 进制标识机器人剩余能量值比例，
仅在机器人剩余能量小于 50%时反馈，其余默认反馈 0x80。机器人初始能
量视为100% 
? bit 0：在剩余能量≥125%时为1，其余情况为0 
? bit 1：在剩余能量≥100%时为1，其余情况为0 
? bit 2：在剩余能量≥50%时为1，其余情况为0 
? bit 3：在剩余能量≥30%时为1，其余情况为0 
? bit 4：在剩余能量≥15%时为1，其余情况为0 
? bit 5：在剩余能量≥5%时为1，其余情况为0 
? bit 6：在剩余能量≥1%时为1，其余情况为0 */
  uint8_t remaining_energy; 
}ext_buff_t; 

typedef struct //伤害状态：0x0206。发送频率：伤害发生后发送，发送范围：单一机器人。
{
	/*bit 0-3：当血量变化类型为装甲伤害，代表装甲ID，
	其中数值为0-4号代表机器人的五个装甲片，其他血量变化类型，
	该变量数值为0。*/
	uint8_t armor_id : 4;
	
/*? 0：装甲模块被弹丸攻击导致扣血 
? 1：装甲模块或超级电容管理模块离线导致扣血 
? 5：装甲模块受到撞击导致扣血 */
	uint8_t HP_deduction_reason : 4;
	
}ext_hurt_data_t; 
//	

typedef struct //实时射击信息：0x0207。发送频率：射击后发送，发送范围：单一机器人
{
	/*弹丸类型： 
? bit 1：17mm弹丸 
? bit 2：42mm弹丸 */
  uint8_t bullet_type;  
	/*发射机构ID： 
? 1： 17mm发射机构  
? 2：保留位 
? 3：42mm发射机构 */
  uint8_t shooter_number; 
  uint8_t launching_frequency; // 弹丸射速（单位：Hz） 
  float initial_speed;  //弹丸初速度（单位：m/s） 
} ext_shoot_data_t;



typedef struct  //子弹剩余发射数：0x0208。发送频率：1Hz周期发送，空中机器人，哨兵机器人以及ICRA机器人主控发送，发送范围：单一机器人。
{ 
  uint16_t projectile_allowance_17mm; 
  uint16_t projectile_allowance_42mm;  //允许发弹量
  uint16_t remaining_gold_coin;//剩余金币数量 
  uint16_t projectile_allowance_fortress;//堡垒增益点提供的储备17mm弹丸允许发弹量； 	
}ext_projectile_allowance_t; 


typedef struct __attribute__((packed))  //机器人RFID状态：0x0209。发送频率：1Hz，发送范围：单一机器人。
{ 
	/*bit位值为1/0的含义：是否已检测到该增益点RFID卡 
? bit 0：己方基地增益点 
? bit 1：己方中央高地增益点 
? bit 2：对方中央高地增益点 
? bit 3：己方梯形高地增益点 
? bit 4：对方梯形高地增益点
? bit 5：己方地形跨越增益点（飞坡）（靠近己方一侧飞坡前） 
? bit 6：己方地形跨越增益点（飞坡）（靠近己方一侧飞坡后） 
? bit 7：对方地形跨越增益点（飞坡）（靠近对方一侧飞坡前） 
? bit 8：对方地形跨越增益点（飞坡）（靠近对方一侧飞坡后） 
? bit 9：己方地形跨越增益点（中央高地下方） 
? bit 10：己方地形跨越增益点（中央高地上方） 
? bit 11：对方地形跨越增益点（中央高地下方） 
? bit 12：对方地形跨越增益点（中央高地上方） 
? bit 13：己方地形跨越增益点（公路下方） 
? bit 14：己方地形跨越增益点（公路上方） 
? bit15：对方地形跨越增益点（公路下方） 
? bit16：对方地形跨越增益点（公路上方） 
? bit 17：己方堡垒增益点 
? bit 18：己方前哨站增益点 
? bit 19：己方与资源区不重叠的补给区/RMUL补给区 
? bit 20：己方与资源区重叠的补给区 
? bit 21：己方装配增益点 
? bit 22：对方装配增益点 
? bit 23：中心增益点（仅 RMUL 适用） 
? bit 24：对方堡垒增益点 
? bit 25：对方前哨站增益点 
? bit 26：己方地形跨越增益点（隧道）（靠近己方一侧公路区下方） 
? bit 27：己方地形跨越增益点（隧道）（靠近己方一侧公路区上方） 
? bit 28：己方地形跨越增益点（隧道）（靠近己方梯形高地较低处） 
? bit 29：己方地形跨越增益点（隧道）（靠近己方梯形高地较高处）
? bit 30：对方地形跨越增益点（隧道）（靠近对方一侧公路区下方） 
? bit 31：对方地形跨越增益点（隧道）（靠近对方一侧公路区上方） 
注：所有RFID卡仅在赛内生效。在赛外，即使检测到对应的RFID卡，对
应值也为0。
*/		
   uint32_t rfid_status;
/*? bit 0：对方地形跨越增益点（隧道）（靠近对方公路一侧下方） 
? bit 1：对方地形跨越增益点（隧道）（靠近对方公路一侧中间） 
? bit 2：对方地形跨越增益点（隧道）（靠近对方公路一侧上方） 
? bit 3：对方地形跨越增益点（隧道）（靠近对方梯形高地较低处） 
? bit 4：对方地形跨越增益点（隧道）（靠近对方梯形高地较中间） 
? bit 5：对方地形跨越增益点（隧道）（靠近对方梯形高地较高处） */
   uint8_t rfid_status_2; 
} ext_rfid_status_t;

typedef struct __attribute__((packed))  //飞镖机器人客户端指令数据：0x020A。发送频率：10Hz，发送范围：单一机器人。
{ 
	/*当前飞镖发射口的状态
	0：关闭；
	1：正在开启或者关闭中
	2：已经开启*/
	uint8_t dart_launch_opening_status; 
    uint8_t reserved;  
	/*切换打击目标时的比赛剩余时间，单位秒，从未切换默认为0。*/
	uint16_t target_change_time;  
	/*最近一次操作手确定发射指令时的比赛剩余时间，单位秒, 初始值为0。*/
	uint16_t latest_launch_cmd_time;
	
}ext_dart_client_cmd_t;

typedef struct __attribute__((packed)) //己方机器人坐标位置：0x020B
{ 
	/*场地围挡在红方补给站附近的交点为坐标原点，沿场地长边向蓝方为X轴正方向，沿场地短边
向红方停机坪为Y轴正方向。 */
  float hero_x;  
  float hero_y;  
  float engineer_x;  
  float engineer_y;  
  float standard_3_x; 
  float standard_3_y;  
  float standard_4_x;  
  float standard_4_y;  
  float reserved_pos_1;  
  float reserved_pos_2; 
}ext_ground_robot_position_t; 

typedef struct __attribute__((packed)) //双方机器人特殊状态：0x020C
{ 
	/*? bit 0：对方 1 号英雄机器人易伤情况 
? bit 1：对方 2 号工程机器人易伤情况 
? bit 2：对方 3 号步兵机器人易伤情况 
? bit 3：对方 4 号步兵机器人易伤情况 
? bit 4：对方空中机器人特殊标识情况 
? bit 5：对方哨兵机器人易伤情况 
? bit 6：己方 1 号英雄机器人特殊标识情
况 
? bit 7：己方 2 号工程机器人特殊标识情
况 
? bit 8：己方 3 号步兵机器人特殊标识情
况
? bit 9：己方 4 号步兵机器人特殊标识情
况 
? bit 10：己方空中机器人特殊标识情况 
? bit 11：己方哨兵机器人特殊标识情况 
? bit 12-15：保留位  */
/*? 对方机器人：在对应机器人被标记进度≥100 时发送 1，被标记进度<100 时发送 0。 
? 己方机器人：在对应机器人被标记进度≥50 时发送 1，被标记进度<50 时发送 0。 */
  uint16_t mark_progress;  
}ext_radar_mark_data_t;

typedef struct __attribute__((packed)) //哨兵状态：0x020D
{  
	/*? bit 0-10：除远程兑换外，哨兵机器人成功兑换的允许发弹量，开局为 
0，在哨兵机器人成功兑换一定允许发弹量后，该值将变为哨兵机器人
成功兑换的允许发弹量值 
? bit 11-14：哨兵机器人成功远程兑换允许发弹量的次数，开局为 0，在
哨兵机器人成功远程兑换允许发弹量后，该值将变为哨兵机器人成功远
程兑换允许发弹量的次数 
? bit 15-18：哨兵机器人成功远程兑换血量的次数，开局为 0，在哨兵机
器人成功远程兑换血量后，该值将变为哨兵机器人成功远程兑换血量的
次数 
? bit 19：哨兵机器人当前是否可以确认免费复活，可以确认免费复活时
值为1，否则为0 
? bit 20：哨兵机器人当前是否可以兑换立即复活，可以兑换立即复活时
值为1，否则为0 
? bit 21-30：哨兵机器人当前若兑换立即复活需要花费的金币数。 
? bit 31：保留 	*/
uint32_t sentry_info; 
	/*? bit 0：哨兵当前是否处于脱战状态，处于脱战状态时为 1，否则为 0
? bit 1-11：队伍 17mm 允许发弹量的剩余可兑换数 
? bit 12-13：哨兵当前姿态，1为进攻姿态，2为防御姿态，3为移动姿态 
? bit 14：己方能量机关是否能够进入正在激活状态，1为当前可激活 
? bit 15：保留位 	
	*/
  uint16_t sentry_info_2; 
}ext_sentry_info_t;

typedef struct __attribute__((packed)) //雷达状态：0X020E
{ /*? bit 0-1：雷达是否拥有触发双倍易伤的机会，开局为0，数值为雷达拥有触
发双倍易伤的机会，至多为2 
? bit 2：对方是否正在被触发双倍易伤 
? 0：对方未被触发双倍易伤 
? 1：对方正在被触发双倍易伤 
? bit 3-4：己方加密等级（即对方干扰波难度等级），开局为1，最高为3 
? bit 5：当前是否可以修改密钥，1为可修改 
? bit 6-7：保留位 */
  uint8_t radar_info; 
}ext_radar_info_t;


///*----------------------机器人交互数据结构体声明-------------------*/


//子内容id     
typedef enum
{
	/*0x200-0x2FF 机器人之间通信 数据长度x≤112 */
	graphic_delete_id 		= 0x0100,
	graphic_single_id		= 0x0101,
	graphic_double_id		= 0x0102,
	graphic_five_id			= 0x0103,
	graphic_seven_id		= 0x0104,
	graphic_character_id	= 0x0110,
	sentry_auto_instruction_id = 0x120,
	radar_auto_instruction_id = 0x121,
	
}ext_client_communicate_ID_e;

typedef struct __attribute__((packed)) //交互数据 机器人间通信：0x0301。 内容ID:0x0200~0x02FF
{ 
  uint16_t data_cmd_id; //子内容id
  uint16_t sender_id; //发送者id
  uint16_t receiver_id; //接收者id,仅限己方通信
  uint8_t user_data[112]; //内容数据段，x最大112
}ext_robot_interaction_data_t; 


typedef struct //客户端删除图形 机器人间通信：0x0301。 内容ID: 0x0100
{ 
	/*0: 空操作；
	1: 删除图层；
	2: 删除所有；*/
	uint8_t delete_type; 
	
	//图层数：0~9
	uint8_t layer; 
	
} ext_interaction_layer_delete_t; 

typedef struct __attribute__((packed)) //客户端图形操作
{  
uint8_t figure_name[3];  
uint32_t operate_tpye:3;  
uint32_t figure_tpye:3;  
uint32_t layer:4;  
uint32_t color:4;  
uint32_t details_a:9; 
uint32_t details_b:9; 
uint32_t width:10;  
uint32_t start_x:11;  
uint32_t start_y:11;  
uint32_t details_c:10;  
uint32_t details_d:11;  
uint32_t details_e:11;  
}graphic_data_struct_t; 

typedef struct //浮点数数据结构体
{ 
	uint8_t 	graphic_name[3]; 
	uint32_t 	operate_tpye:3; 
	uint32_t 	graphic_tpye:3; 
	uint32_t 	layer:4; 
	uint32_t 	color:4; 
	uint32_t 	start_angle:9; 	//字体大小
	uint32_t 	end_angle:9; 	//小数位有效个数
	uint32_t 	width:10; 
	
	uint32_t 	start_x:11; 
	uint32_t 	start_y:11; 
	int32_t 	graphic_float; 

} graphic_float_struct_t;

typedef struct  //客户端绘制一个图形 机器人间通信：0x0301。 内容ID: 0x0101
{ 
   graphic_data_struct_t grapic_data_struct;

} ext_client_custom_graphic_single_t;



typedef struct //客户端绘制二个图形 机器人间通信：0x0301。  内容ID: 0x0102
{ 
   graphic_data_struct_t grapic_data_struct[2]; 
 
} ext_client_custom_graphic_double_t;


typedef struct //客户端绘制五个图形 机器人间通信：0x0301。  内容ID: 0x0103
{ 
   graphic_data_struct_t grapic_data_struct[5]; 
 
} ext_client_custom_graphic_five_t;


typedef struct //客户端绘制七个图形 机器人间通信：0x0301。  内容ID: 0x0104
{ 
   graphic_data_struct_t grapic_data_struct[7]; 
	
} ext_client_custom_graphic_seven_t;


typedef struct //客户端绘制字符 机器人间通信：0x0301。 内容ID: 0x0110
{ 
   graphic_data_struct_t grapic_data_struct; 
   uint8_t data[30]; 
	
} ext_client_custom_character_t;

typedef struct __attribute__((packed)) //哨兵自主决策指令 机器人间通信：0x0301。 内容ID: 0x0120
{ 
 uint32_t sentry_cmd;  
} sentry_cmd_t; 

typedef struct __attribute__((packed)) //雷达自主决策指令 机器人间通信：0x0301。 内容ID: 0x0121
{ 
  uint8_t radar_cmd; 
  uint8_t password_cmd; 
uint8_t password_1; 
uint8_t password_2; 
uint8_t password_3; 
uint8_t password_4; 
uint8_t password_5; 
uint8_t password_6; 
} radar_cmd_t; 
//???????????
typedef struct __attribute__((packed))//设置图传出图信道：0x0F01 
{
	/*设置值1-6：设置信道为1~6； 
反馈值0：设置信道成功； 
反馈值1：图传启动中，无法设置信道； 
反馈值2：设置信道有误，无法设置。*/
	uint8_t image_transmission_null;
	uint8_t image_transmission_set;
}image_transmission_set_t;

//typedef __pack struct//设置图传出图信道：0x0F02 
//{
///*数据段无需信息，仅发送该命令码即可查询图传出图
//信道。 
//反馈值0：未设置信道； 
//反馈值1~6：当前运行的信道。 */
//	uint8_t image_query_cmd;//0x00
//}image_query_cmd_t;
///*-----------------小地图交互数据结构体声明-----------------*/
typedef struct __attribute__((packed)) //云台手向机器人发送固定数据：0x0303 触发时发送，两次发送间隔不得低于0.5秒。
{ 
float target_position_x; 
float target_position_y; 
uint8_t cmd_keyboard; //云台手按下的键盘按键通用键值 
uint8_t target_robot_id; 
uint16_t cmd_source; //信息来源ID 
}map_command_t; 
//客户端


typedef struct __attribute__((packed)) //小地图接收信息标识：0x0305。最大接收频率：10Hz。
{  
	/*当x、y超出边界时显示在对应边缘处，当x、y均为0时，视为未发送此机器人坐标。 */
//雷达站发送的坐标信息可以被所有己方操作手在第一视角小地图看到。
//哨兵机器人或半自动控制方式的机器人可通过常规链路向对应的操作手选手端发送路径坐标数据，该路径会在小地图上显示。 	
  uint16_t hero_position_x; 
  uint16_t hero_position_y; 
  uint16_t engineer_position_x; 
  uint16_t engineer_position_y; 
  uint16_t infantry_3_position_x; 
  uint16_t infantry_3_position_y; 
  uint16_t infantry_4_position_x; 
  uint16_t infantry_4_position_y; 
  uint16_t infantry_5_position_x; 
  uint16_t infantry_5_position_y; 
  uint16_t sentry_position_x; 
  uint16_t sentry_position_y; 
} map_robot_data_t; 

typedef struct __attribute__((packed)) //向任意操作手发送自定义消息：0x0307
{ 
	/*1：到目标点攻击 
2：到目标点防守 
3：移动到目标点 */
uint8_t intention; 
/*小地图左下角为坐标原点，水平向右为X轴正
方向，竖直向上为Y轴正方向。*/	
uint16_t start_position_x; 
uint16_t start_position_y; 
/*路径点增量数组,增量相较于上一个点位进行计算，共49个新
点位，X与Y轴增量对应组成点位 */	
int8_t delta_x[49]; 
int8_t delta_y[49]; 
uint16_t sender_id; 
}map_data_t; 

typedef struct __attribute__((packed)) //发送utf-16中文：0x0308
{  
uint16_t sender_id; 
uint16_t receiver_id; 
uint8_t user_data[30]; 
} custom_info_t; 
/*-------------------图传链路数据--------------------*/
typedef struct __attribute__((packed)) //自定义控制器(操作手-》机器人) 0x0302
{ 
uint8_t data[30]; 
}custom_robot_data_t; 

typedef struct __attribute__((packed)) //自定义控制器(机器人-》操作手) 0x0309
{ 
uint8_t data[30]; //30字节
}robot_custom_data_t; 

typedef struct __attribute__((packed)) //自定义控制器(机器人-》操作手) 0x0310 无重传
{  
uint8_t data[150];  //150字节
}robot_custom_data_2_t; 

 
/*------------------------非链路数据---------------------------*/
typedef struct __attribute__((packed)) //自定义控制器模拟键鼠0x0306
{ 
  uint16_t key_value; 
  uint16_t x_position:12; 
  uint16_t mouse_left:4; 
  uint16_t y_position:12; 
  uint16_t mouse_right:4;
  uint16_t reserved; 
}custom_client_data_t; 	
///*-----------------格式指针声明-----------------*/


//裁判系统整帧数据帧头格式指针声明

typedef struct 
{
	struct
	{
		uint8_t SOF;
		uint16_t data_length;
		uint8_t seq;
		uint8_t CRC_8;	
		
	}frame_header;
		
	uint16_t cmd_id;
	
	uint8_t data_0;
		
} RS_frame_point_t;


//0x0301数据段帧头格式指针说明

typedef struct 
{
	uint16_t  data_cmd_id; 
	uint16_t  sender_ID; 
	uint16_t  receiver_ID;
	
	uint8_t  data_0;
	
} Data_frame_point_t;

///*-----------------裁判系统结构体声明-----------------*/
typedef __packed struct //键鼠数据：0x0304 
{
    int16_t mouse_x;    // 右正
    int16_t mouse_y;    // 上正
    int16_t mouse_z;    // 前正
    int8_t left_button_down;    // 0未按下
    int8_t right_button_down;   // 0未按下
    uint16_t keyboard_value;    // 同遥控器链路
	uint16_t reserved; 
}remote_control_t; 
typedef __packed struct
{
    uint8_t sof_1;
    uint8_t sof_2;
    uint64_t ch_0:11;//右横
    uint64_t ch_1:11;//右上
    uint64_t ch_2:11;//左上
    uint64_t ch_3:11;//左横
    uint64_t mode_sw:2;//中间滑块，从左到右为0，1，2
    uint64_t pause:1;//带有H的按键
    uint64_t fn_1:1;//fn
    uint64_t fn_2:1;//fn右边的
    uint64_t wheel:11;//滑轮
    uint64_t trigger:1;//相机键

    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t mouse_left:2;
    uint8_t mouse_right:2;
    uint8_t mouse_middle:2;
    uint16_t key;
    uint16_t crc16;
}new_remote_data_t;

typedef struct 
{
	volatile uint8_t  RS_rx_buf[2][RS_RX_BUF_NUM]; //原始接收数据
	uint8_t  RS_tx_buf[RS_TX_BUF_NUM];    //原始发送数据
	
	uint16_t  this_time_rx_len;            //当次接收到的数据长度

	RS_frame_point_t    *RS_frame_point;    //裁判系统帧头格式指针
	Data_frame_point_t  *Data_frame_point;  //数据段帧头格式指针
	
	/*裁判系统数据,常规链路*/
	ext_game_status_t				 ext_game_status;//比赛状态信息0x0001
	ext_game_result_t				 ext_game_result;//比赛结果信息0x0002
	ext_game_robot_HP_t				 ext_game_robot_HP;//机器人血量信息0x0003
	ext_event_data_t				 ext_event_data;//场地事件信息0x0101
	ext_referee_warning_t			 ext_referee_warning;//裁判警告信息0x0104
	ext_dart_info_t      			 ext_dart_info;//飞镖发射信息0x0105
	ext_robot_status_t          	 ext_robot_status;  //机器人状态数据0x0201
	ext_power_heat_data_t            ext_power_heat_data;   //实时底盘缓冲能量和射击热量数据0x0202	
	ext_robot_pos_t					 ext_robot_pos;//机器人位置数据0x0203
	ext_buff_t						 ext_buff;//机器人增益和底盘能量数据0x0204
	ext_hurt_data_t                  ext_hurt_data;        //伤害状态数据0x0206	
	ext_shoot_data_t				 ext_shoot_data;//实时射击信息0x0207
	ext_projectile_allowance_t       ext_projectile_allowance;//允许发弹量0x0208
	ext_rfid_status_t                ext_rfid_status;  //RFID状态信息0x0209
	ext_dart_client_cmd_t			 ext_dart_client_cmd;//飞镖客户端指令数据0x020A
	ext_ground_robot_position_t		 ext_ground_robot_position;//地面机器人位置数据0x020B
	ext_radar_mark_data_t			 ext_radar_mark_data;//雷达标记进度数据0x020C 
	ext_sentry_info_t				 ext_sentry_info;//哨兵自主决策信息同步0x020D 
	ext_radar_info_t				 ext_radar_info;//雷达自主决策信息同步0x020E
	ext_robot_interaction_data_t	 ext_robot_interaction_data;//机器人交互数据，发送方触发发送，频率上限为30Hz 0x0301
	map_command_t					 map_command;//选手端小地图交互数据，选手端触发发送,半自动控制用 0x0303
	map_robot_data_t				 map_robot_data;//选手端小地图接收雷达数据，频率上限为5Hz 0x0305
	map_data_t						 map_data;//哨兵发送小地图路径数据0x0307
	custom_info_t 					 custom_info_t;//己方机器人向选手端发送自定义消息0x0308
	
	remote_control_t          		 Image_trans_remote;//图传数据	
	new_remote_data_t				 *new_remote_data_point;
	new_remote_data_t				 new_remote_data;
	
}Referee_System_t;




extern Referee_System_t  Referee_System;

#pragma pack(pop)

void  Referee_Sys_Init(void);      //裁判系统初始化
const Referee_System_t *get_referee_data_point(void);  //获取裁判系统指针
uint8_t get_robot_id(void);
void Referee_Data_Receive(uint8_t *data);
void Referee_0x0301Data_Receive(uint8_t *data);
void Referee_Data_Process(volatile uint8_t *data);

#endif
