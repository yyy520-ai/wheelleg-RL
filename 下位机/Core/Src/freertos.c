/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "queue.h"
#include "can_frame.h"
#include "app_preference.h"
#include "mc02_imu_config.h"
#include "mc02_imu.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
#if MC02_IMU_ENABLED
osThreadId_t MC02_IMU_TaskHandle;
static StaticTask_t MC02_IMU_TaskControlBlock;
static union { uint64_t alignment; StackType_t words[768]; } MC02_IMU_TaskStack;
static const osThreadAttr_t MC02_IMU_attributes = {
  .name = "MC02_IMU",
  .cb_mem = &MC02_IMU_TaskControlBlock,
  .cb_size = sizeof(MC02_IMU_TaskControlBlock),
  .stack_mem = MC02_IMU_TaskStack.words,
  .stack_size = sizeof(MC02_IMU_TaskStack.words),
  .priority = (osPriority_t) osPriorityNormal,
};
#endif

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for RTOSsystem_task */
osThreadId_t RTOSsystem_taskHandle;
const osThreadAttr_t RTOSsystem_task_attributes = {
  .name = "RTOSsystem_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow2,
};
/* Definitions for Gimbal_task */
osThreadId_t Gimbal_taskHandle;
const osThreadAttr_t Gimbal_task_attributes = {
  .name = "Gimbal_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow5,
};
/* Definitions for Correspond_task */
osThreadId_t Correspond_taskHandle;
static StaticTask_t Correspond_TaskControlBlock;
static union { uint64_t alignment; StackType_t words[768]; } Correspond_TaskStack;
const osThreadAttr_t Correspond_task_attributes = {
  .name = "Correspond_task",
  .cb_mem = &Correspond_TaskControlBlock,
  .cb_size = sizeof(Correspond_TaskControlBlock),
  .stack_mem = Correspond_TaskStack.words,
  .stack_size = sizeof(Correspond_TaskStack.words),
  .priority = (osPriority_t) osPriorityLow4,
};
/* Definitions for CAN1_Rx_task */
osThreadId_t CAN1_Rx_taskHandle;
const osThreadAttr_t CAN1_Rx_task_attributes = {
  .name = "CAN1_Rx_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};
/* Definitions for CAN2_Rx_task */
osThreadId_t CAN2_Rx_taskHandle;
const osThreadAttr_t CAN2_Rx_task_attributes = {
  .name = "CAN2_Rx_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};
/* Definitions for Serial_Rx_task */
osThreadId_t Serial_Rx_taskHandle;
const osThreadAttr_t Serial_Rx_task_attributes = {
  .name = "Serial_Rx_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};
/* Definitions for DR16_Rx_task */
osThreadId_t DR16_Rx_taskHandle;
const osThreadAttr_t DR16_Rx_task_attributes = {
  .name = "DR16_Rx_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};
/* Definitions for CAN3_Rx_task */
osThreadId_t CAN3_Rx_taskHandle;
const osThreadAttr_t CAN3_Rx_task_attributes = {
  .name = "CAN3_Rx_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};
/* Definitions for Chassis_task */
osThreadId_t Chassis_taskHandle;
const osThreadAttr_t Chassis_task_attributes = {
  .name = "Chassis_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow5,
};
/* Definitions for UIDraw_task */
osThreadId_t UIDraw_taskHandle;
const osThreadAttr_t UIDraw_task_attributes = {
  .name = "UIDraw_task",
  .stack_size = 640 * 4,
  .priority = (osPriority_t) osPriorityLow3,
};
/* Definitions for Referee_Rx_task */
osThreadId_t Referee_Rx_taskHandle;
const osThreadAttr_t Referee_Rx_task_attributes = {
  .name = "Referee_Rx_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
// 任务消息队列
QueueHandle_t CAN1_Rx_Queue;
QueueHandle_t CAN2_Rx_Queue;
QueueHandle_t CAN3_Rx_Queue;
QueueHandle_t Serial_Rx_Queue;
QueueHandle_t Referee_Rx_Queue;
QueueHandle_t DR16_Rx_Queue;
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
extern void RTOSsystem_Task(void *argument);
extern void Gimbal_Task(void *argument);
extern void Correspond_Task(void *argument);
extern void Message_Init(void);
extern void CAN1_Rx_Task(void *argument);
extern void CAN2_Rx_Task(void *argument);
extern void Serial_Rx_Task(void *argument);
extern void DR16_Rx_Task(void *argument);
extern void CAN3_Rx_Task(void *argument);
extern void Chassis_Task(void *argument);
extern void UIDraw_Task(void *argument);
extern void Referee_Rx_Task(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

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

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
	CAN1_Rx_Queue = xQueueCreate(8, sizeof(CanRxMsg));
	CAN2_Rx_Queue = xQueueCreate(8, sizeof(CanRxMsg));
	CAN3_Rx_Queue = xQueueCreate(8, sizeof(CanRxMsg));
	Serial_Rx_Queue = xQueueCreate(4, sizeof(ID_Data_t));
	Referee_Rx_Queue = xQueueCreate(2, sizeof(uint8_t *));
	DR16_Rx_Queue = xQueueCreate(2, sizeof(uint8_t *));
  /* USER CODE END RTOS_QUEUES */

  /* Queues exist; initialize protocols before any receiver thread can run. */
  Message_Init();

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of RTOSsystem_task */
  RTOSsystem_taskHandle = osThreadNew(RTOSsystem_Task, NULL, &RTOSsystem_task_attributes);

  /* creation of Gimbal_task */
  Gimbal_taskHandle = osThreadNew(Gimbal_Task, NULL, &Gimbal_task_attributes);

  /* creation of Correspond_task */
  Correspond_taskHandle = osThreadNew(Correspond_Task, NULL, &Correspond_task_attributes);
  if (Correspond_taskHandle == NULL) { Error_Handler(); }

  /* creation of CAN1_Rx_task */
  CAN1_Rx_taskHandle = osThreadNew(CAN1_Rx_Task, NULL, &CAN1_Rx_task_attributes);

  /* creation of CAN2_Rx_task */
  CAN2_Rx_taskHandle = osThreadNew(CAN2_Rx_Task, NULL, &CAN2_Rx_task_attributes);

  /* creation of Serial_Rx_task */
  Serial_Rx_taskHandle = osThreadNew(Serial_Rx_Task, NULL, &Serial_Rx_task_attributes);

  /* creation of DR16_Rx_task */
  DR16_Rx_taskHandle = osThreadNew(DR16_Rx_Task, NULL, &DR16_Rx_task_attributes);

  /* creation of CAN3_Rx_task */
  CAN3_Rx_taskHandle = osThreadNew(CAN3_Rx_Task, NULL, &CAN3_Rx_task_attributes);

  /* creation of Chassis_task */
  Chassis_taskHandle = osThreadNew(Chassis_Task, NULL, &Chassis_task_attributes);

  /* creation of UIDraw_task */
  UIDraw_taskHandle = osThreadNew(UIDraw_Task, NULL, &UIDraw_task_attributes);

  /* creation of Referee_Rx_task */
  Referee_Rx_taskHandle = osThreadNew(Referee_Rx_Task, NULL, &Referee_Rx_task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
#if MC02_IMU_ENABLED
  MC02_IMU_TaskHandle = osThreadNew(MC02_IMU_Task, NULL, &MC02_IMU_attributes);
  if (MC02_IMU_TaskHandle == NULL) { Error_Handler(); }
#endif
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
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

