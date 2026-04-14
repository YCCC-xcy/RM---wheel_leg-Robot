/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
osSemaphoreId imuBinarySem01Handle;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId Bmi088_taskHandle;
uint32_t Bmi088_taskBuffer[ 1024 ];
osStaticThreadDef_t Bmi088_taskControlBlock;
osThreadId Led_taskHandle;
osThreadId Gimbal_controlHandle;
osThreadId Shoot_controlHandle;
osThreadId Vofa_taskHandle;
osThreadId Communicate_tasHandle;
//osThreadId DETECT_TASKHandle;
osSemaphoreId imuBinarySem01Handle;
osStaticSemaphoreDef_t imuBinarySem01ControlBlock;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */


/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
extern void bmi088_task(void const * argument);
extern void led_task(void const * argument);
extern void gimbal_control(void const * argument);
extern void shoot_control(void const * argument);
extern void vofa_task(void const * argument);
extern void communicate_task(void const * argument);
extern void detect_task(void const * argument);
extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* definition and creation of imuBinarySem01 */
  osSemaphoreStaticDef(imuBinarySem01, &imuBinarySem01ControlBlock);
  imuBinarySem01Handle = osSemaphoreCreate(osSemaphore(imuBinarySem01), 1);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of Bmi088_task */
  osThreadStaticDef(Bmi088_task, bmi088_task, osPriorityHigh, 0, 1024, Bmi088_taskBuffer, &Bmi088_taskControlBlock);
  Bmi088_taskHandle = osThreadCreate(osThread(Bmi088_task), NULL);

  /* definition and creation of Led_task */
  osThreadDef(Led_task, led_task, osPriorityNormal, 0, 128);
  Led_taskHandle = osThreadCreate(osThread(Led_task), NULL);

  /* definition and creation of Gimbal_control */
  osThreadDef(Gimbal_control, gimbal_control, osPriorityHigh, 0, 256);
  Gimbal_controlHandle = osThreadCreate(osThread(Gimbal_control), NULL);

  /* definition and creation of Shoot_control */
  osThreadDef(Shoot_control, shoot_control, osPriorityHigh, 0, 256);
  Shoot_controlHandle = osThreadCreate(osThread(Shoot_control), NULL);

  /* definition and creation of Vofa_task */
  osThreadDef(Vofa_task, vofa_task, osPriorityIdle, 0, 128);
  Vofa_taskHandle = osThreadCreate(osThread(Vofa_task), NULL);

  /* definition and creation of Communicate_tas */
  osThreadDef(Communicate_tas, communicate_task, osPriorityNormal, 0, 256);
  Communicate_tasHandle = osThreadCreate(osThread(Communicate_tas), NULL);

//	osThreadDef(DETECT_TASK, detect_task, osPriorityBelowNormal, 0, 128);
//  DETECT_TASKHandle = osThreadCreate(osThread(DETECT_TASK), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_DEVICE */
//  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
