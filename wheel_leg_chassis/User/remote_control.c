/*
 * @Description: 
 * @Author: Ali.
 * @Date: 2025-09-27 18:15:10
 * @LastEditTime: 2025-10-05 11:53:08
 * @LastEditors: Ali.
 */

//******************************************************WangCaofan******************************************************************** */


/* Includes ------------------------------------------------------------------*/
#include "remote_control.h"
#include "cmsis_os.h"
#include "main.h"
#include "bsp_uart.h"
//#include "ramp.h"

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief remote control structure variable
 */
 Remote_Info_Typedef remote_ctrl={
	.online_cnt = 0xFAU,
	.rc_lost = true,
};

/**
 * @brief remote control usart RxDMA MultiBuffer
 */
__attribute__((section (".AXI_SRAM"))) uint8_t SBUS_MultiRx_Buf[2][SBUS_RX_BUF_NUM];
 
/* Private variables ---------------------------------------------------------*/
/**
 * @brief structure that contains the information of keyboard
 */
KeyBoard_Info_Typedef KeyBoard_Info;

/* Private function prototypes -----------------------------------------------*/
/**
  * @brief  Update the status of keyboard
  */
static void Key_Status_Update(KeyBoard_Info_Typedef *KeyInfo,bool KeyBoard_Status);

/**
  * @brief  convert the remote control received message
  * @param  sbus_buf: pointer to a array that contains the information of the received message.
  * @param  remote_ctrl: pointer to a Remote_Info_Typedef structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void SBUS_TO_RC(volatile const uint8_t *sbus_buf, Remote_Info_Typedef  *remote_ctrl)
{
    if (sbus_buf == NULL || remote_ctrl == NULL) return;

    /* Channel 0, 1, 2, 3 */
    remote_ctrl->rc.ch[0] = (  sbus_buf[0]       | (sbus_buf[1] << 8 ) ) & 0x07ff;                            //!< Channel 0
    remote_ctrl->rc.ch[1] = ( (sbus_buf[1] >> 3) | (sbus_buf[2] << 5 ) ) & 0x07ff;                            //!< Channel 1
    remote_ctrl->rc.ch[2] = ( (sbus_buf[2] >> 6) | (sbus_buf[3] << 2 ) | (sbus_buf[4] << 10) ) & 0x07ff;      //!< Channel 2
    remote_ctrl->rc.ch[3] = ( (sbus_buf[4] >> 1) | (sbus_buf[5] << 7 ) ) & 0x07ff;                            //!< Channel 3
    remote_ctrl->rc.ch[4] = (  sbus_buf[16] 	   | (sbus_buf[17] << 8) ) & 0x07ff;                 			      //!< Channel 4

    /* Switch left, right */
    remote_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                  //!< Switch left
    remote_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;             //!< Switch right

    /* Mouse axis: X, Y, Z */
    remote_ctrl->mouse.x = sbus_buf[6]  | (sbus_buf[7] << 8);                    //!< Mouse X axis
    remote_ctrl->mouse.y = sbus_buf[8]  | (sbus_buf[9] << 8);                    //!< Mouse Y axis
    remote_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis

    /* Mouse Left, Right Is Press  */
    remote_ctrl->mouse.press_l = sbus_buf[12];                                  //!< Mouse Left Is Press
    remote_ctrl->mouse.press_r = sbus_buf[13];                                  //!< Mouse Right Is Press

    /* KeyBoard value */
    remote_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value
    remote_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);                 // NULL

    remote_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    remote_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    remote_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    remote_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    remote_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
    
		/* reset the online count */
		remote_ctrl->online_cnt = 0xFAU;
		
		/* reset the lost flag */
		remote_ctrl->rc_lost = false;
   
}
//------------------------------------------------------------------------------

/**
  * @brief  clear the remote control data while the device offline
  * @param  remote_ctrl: pointer to a Remote_Info_Typedef structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void Remote_Message_Moniter(Remote_Info_Typedef  *remote_ctrl)
{
  /* Juege the device status */
  if(remote_ctrl->online_cnt <= 0x32U)
  {
    /* clear the data */
    memset(&remote_ctrl->rc, 0, sizeof(remote_ctrl->rc));
    memset(&remote_ctrl->mouse, 0, sizeof(remote_ctrl->mouse));
    remote_ctrl->key.v = 0;
    remote_ctrl->rc_lost = true;
		
  }
  else if(remote_ctrl->online_cnt > 0)
  {
    /* online count decrements which reseted in received interrupt  */
    remote_ctrl->online_cnt--;
  }
}
/************************************************remote_control task****************************************************************************** */


//or to change by adding this bsp_usart_init into main.c & remove the remote_message_moniter into ****void SysTick_Handler(void)
//{
//HAL_IncTick();
//// 1 ms ��һ��
//Remote_Message_Moniter(&g_remote);   // ��������
//}***
void remote_control(void const * argument)
{
//	BSP_USART_Init();   //mutibuffer recieve 
	while(1)
	{
    Remote_Message_Moniter(&remote_ctrl);    
    osDelay(10);
	}
}
/************************************************where to be used?********************************************************************** */
/**
 * @brief 
 * 
 * @param value 
 * @return int16_t 
 */
static int16_t RC_abs(int16_t value)
{
    if (value > 0)
    {
        return value;
    }
    else
    {
        return -value;
    }
}
/**
 * @brief 
 * 
 * @return uint8_t 
 */
uint8_t RC_data_is_error(void)
{
    if (RC_abs(remote_ctrl.rc.ch[0]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(remote_ctrl.rc.ch[1]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(remote_ctrl.rc.ch[2]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(remote_ctrl.rc.ch[3]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (remote_ctrl.rc.s[0] == 0)
    {
        goto error;
    }
    if (remote_ctrl.rc.s[1] == 0)
    {
        goto error;
    }
    return 0;

error:
    remote_ctrl.rc.ch[0] = 0;
    remote_ctrl.rc.ch[1] = 0;
    remote_ctrl.rc.ch[2] = 0;
    remote_ctrl.rc.ch[3] = 0;
    remote_ctrl.rc.ch[4] = 0;
    remote_ctrl.rc.s[0] = RC_SW_DOWN;
    remote_ctrl.rc.s[1] = RC_SW_DOWN;
    remote_ctrl.mouse.x = 0;
    remote_ctrl.mouse.y = 0;
    remote_ctrl.mouse.z = 0;
    remote_ctrl.mouse.press_l = 0;
    remote_ctrl.mouse.press_r = 0;
    remote_ctrl.key.v = 0;
    return 1;
}
/**
  * @brief          ��ȡң��������ָ��
  * @param[in]      none
  * @retval         ң��������ָ��
  */
const Remote_Info_Typedef  *get_remote_control_point(void)
{
    return &remote_ctrl;
}
