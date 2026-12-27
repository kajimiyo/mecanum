/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include <stdio.h>
#include "INS_Task.h"
#include "LED.h"
#include "mecanum.h"
#include "control.h"
#include "control_config.h"
#include "OLED.h"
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

/* USER CODE END Variables */
/* Definitions for myDisplayTask */
osThreadId_t myDisplayTaskHandle;
const osThreadAttr_t myDisplayTask_attributes = {
  .name = "myDisplayTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for myINSTask */
osThreadId_t myINSTaskHandle;
const osThreadAttr_t myINSTask_attributes = {
  .name = "myINSTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for myMotorTask */
osThreadId_t myMotorTaskHandle;
const osThreadAttr_t myMotorTask_attributes = {
  .name = "myMotorTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for myControlTask */
osThreadId_t myControlTaskHandle;
const osThreadAttr_t myControlTask_attributes = {
  .name = "myControlTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDisplayTask(void *argument);
void StartINSTask(void *argument);
void StartMotorTask(void *argument);
void StartControlTask(void *argument);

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
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of myDisplayTask */
  myDisplayTaskHandle = osThreadNew(StartDisplayTask, NULL, &myDisplayTask_attributes);

  /* creation of myINSTask */
  myINSTaskHandle = osThreadNew(StartINSTask, NULL, &myINSTask_attributes);

  /* creation of myMotorTask */
  myMotorTaskHandle = osThreadNew(StartMotorTask, NULL, &myMotorTask_attributes);

  /* creation of myControlTask */
  myControlTaskHandle = osThreadNew(StartControlTask, NULL, &myControlTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDisplayTask */
/**
  * @brief  Function implementing the myDisplayTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDisplayTask */
void StartDisplayTask(void *argument)
{
  /* USER CODE BEGIN StartDisplayTask */
  LED_Init();
  OLED_Init();

  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDisplayTask */
}

/* USER CODE BEGIN Header_StartINSTask */
/**
* @brief Function implementing the myINSTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartINSTask */
void StartINSTask(void *argument)
{
  /* USER CODE BEGIN StartINSTask */
  ICM42688_Init();
  INS_Init();

  OLED_ShowString(1,1,"IMU:");
  OLED_ShowHexNum(1, 7, (uint32_t)INS_Info.imu_init_status, 2);
  OLED_ShowHexNum(1, 10, INS_Info.mag_init_status, 2);

  uint8_t Count = 0;
  uint32_t tick = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    INS_Task();
    tick += 5;
    osDelayUntil(tick);
  }
  /* USER CODE END StartINSTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the myMotorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  (void)argument;
  mecanum_init();
  uint32_t tick = osKernelGetTickCount();

  for (;;)
  {
    Control_MotorUpdate();

    tick += pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    if (osDelayUntil(tick) != osOK)
    {
      tick = osKernelGetTickCount();
    }
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
* @brief Function implementing the myControlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  (void)argument;
  Control_Init();
  uint32_t tick = osKernelGetTickCount();

  for (;;)
  {
    Control_Update();
    Control_FeedbackUpdate();

    tick += pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    if (osDelayUntil(tick) != osOK)
    {
      tick = osKernelGetTickCount();
    }
  }
  /* USER CODE END StartControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

