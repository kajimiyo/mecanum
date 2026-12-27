/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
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

#include "debug_log.h"
#include "queue.h"
#include "usart.h"
#include "video_capture.h"
#include "video_control.h"
#include "VIT_Test.h"
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define CAPTURE_EVENT_FLAG (1U << 0)
#define SLOT_AVAILABLE     (1U << 1)
#define FRAME_AVAILABLE    (1U << 0)
#define VIT_AVAILABLE      (1U << 0)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static QueueHandle_t results;

/* USER CODE END Variables */
/* Definitions for myVITTask */
osThreadId_t myVITTaskHandle;
const osThreadAttr_t myVITTask_attributes = {
  .name = "myVITTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for myCaptureTask */
osThreadId_t myCaptureTaskHandle;
const osThreadAttr_t myCaptureTask_attributes = {
  .name = "myCaptureTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for myProgressTask */
osThreadId_t myProgressTaskHandle;
const osThreadAttr_t myProgressTask_attributes = {
  .name = "myProgressTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myControlTask */
osThreadId_t myControlTaskHandle;
const osThreadAttr_t myControlTask_attributes = {
  .name = "myControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for myLogTask */
osThreadId_t myLogTaskHandle;
const osThreadAttr_t myLogTask_attributes = {
  .name = "myLogTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
int _write(int file, char *ptr, int len)
{
  (void)file;
  return HAL_UART_Transmit(&huart1, (const uint8_t *)ptr, (uint16_t)len, 100U) == HAL_OK ? len : -1;
  // return CDC_Transmit_FS((uint8_t *)ptr, len) == USBD_OK ? len : -1;
}
/* USER CODE END FunctionPrototypes */

void StartVITTask(void *argument);
void StartCaptureTask(void *argument);
void StartProgressTask(void *argument);
void StartControlTask(void *argument);
void StartLogTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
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
  results = xQueueCreate(1, sizeof(VisionResult_t));
  if (!results || !debug_log_init()) Error_Handler();
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of myVITTask */
  myVITTaskHandle = osThreadNew(StartVITTask, NULL, &myVITTask_attributes);

  /* creation of myCaptureTask */
  myCaptureTaskHandle = osThreadNew(StartCaptureTask, NULL, &myCaptureTask_attributes);

  /* creation of myProgressTask */
  myProgressTaskHandle = osThreadNew(StartProgressTask, NULL, &myProgressTask_attributes);

  /* creation of myControlTask */
  myControlTaskHandle = osThreadNew(StartControlTask, NULL, &myControlTask_attributes);

  /* creation of myLogTask */
  myLogTaskHandle = osThreadNew(StartLogTask, NULL, &myLogTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  if (!myCaptureTaskHandle || !myProgressTaskHandle || !myVITTaskHandle ||
      !myControlTaskHandle || !myLogTaskHandle) Error_Handler();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartVITTask */
/**
  * @brief  Function implementing the myVITTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartVITTask */
void StartVITTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartVITTask */
  (void)argument;
  for (;;) {
    if (video_vit_get_mode() == VIT_MODE_OFF) {
      osDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (VIT_Test_Init() == WIFI_SPI_OK) {
      for (;;) {
        osThreadFlagsWait(VIT_AVAILABLE, osFlagsWaitAny, osWaitForever);
        WifiSpiStatus cause = WIFI_SPI_OK;
        VideoVitStatus status = video_vit_send_frame(&cause);
        if (status != VIDEO_VIT_OK && status != VIDEO_VIT_NO_FRAME) {
          debug_log_vit_frame_result(status, cause);
          break;
        }
      }
    }
    osDelay(pdMS_TO_TICKS(2000));
  }
  /* USER CODE END StartVITTask */
}

/* USER CODE BEGIN Header_StartCaptureTask */
/**
* @brief Function implementing the myCaptureTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCaptureTask */
void StartCaptureTask(void *argument)
{
  /* USER CODE BEGIN StartCaptureTask */
  (void)argument;
  uint16_t chip;
  MT9V034_Status status;
  while ((status = video_capture_init(&chip)) != MT9V034_OK) {
    debug_log_capture_init_failed(status, chip);
    osDelay(pdMS_TO_TICKS(1000));
  }

  bool published = false;
  for (;;) {
    /* 先尝试启动下一帧。先清旧事件再检查状态，避免错过释放或快速完成。 */
    osThreadFlagsClear(CAPTURE_EVENT_FLAG | SLOT_AVAILABLE);
    status = video_capture_start();
    if (published) osThreadFlagsSet(myProgressTaskHandle, FRAME_AVAILABLE);
    published = false;
    if (status == MT9V034_BUSY) {
      osThreadFlagsWait(SLOT_AVAILABLE, osFlagsWaitAny, osWaitForever);
      continue;
    }
    if (status == MT9V034_PENDING) {
      uint32_t wait = pdMS_TO_TICKS(VIDEO_CAPTURE_TIMEOUT_MS);
      do {
        osThreadFlagsWait(CAPTURE_EVENT_FLAG, osFlagsWaitAny, wait);
        status = video_capture_finish();
        wait = 1U;
      } while (status == MT9V034_PENDING);
      published = status == MT9V034_OK;
    }
    if (!published) osDelay(pdMS_TO_TICKS(5));
  }
  /* USER CODE END StartCaptureTask */
}

/* USER CODE BEGIN Header_StartProgressTask */
/**
* @brief Function implementing the myProgressTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartProgressTask */
void StartProgressTask(void *argument)
{
  /* USER CODE BEGIN StartProgressTask */
  (void)argument;
  static VisionDebug debug;
  Vision_Init();
  for (;;) {
    osThreadFlagsWait(FRAME_AVAILABLE, osFlagsWaitAny, osWaitForever);
    MT9V034_Frame frame;
    if (!video_capture_acquire(&frame)) continue;
    /* 领取最新帧时也可能回收了另一张过期帧。 */
    if (video_capture_waiting()) osThreadFlagsSet(myCaptureTaskHandle, SLOT_AVAILABLE);
    uint32_t start = DWT->CYCCNT;
    ImageView view = {frame.pixels, frame.width, frame.height, frame.stride};
    VisionResult_t result = Vision_Process(view, frame.frame_id, frame.timestamp_ms, &debug);
    uint32_t cycles = DWT->CYCCNT - start;
    debug.elapsed_us = cycles / (SystemCoreClock / 1000000U);
    xQueueOverwrite(results, &result);
    debug_log_vision(&result, &debug);
    bool submitted = video_vit_submit(&frame, &debug, &result);
    if (!video_capture_release(&frame)) Error_Handler();
    if (video_capture_waiting()) osThreadFlagsSet(myCaptureTaskHandle, SLOT_AVAILABLE);
    if (submitted) osThreadFlagsSet(myVITTaskHandle, VIT_AVAILABLE);
  }
  /* USER CODE END StartProgressTask */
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
  VideoControlState control = {0};
  uint32_t tick = osKernelGetTickCount();
  for (;;) {
#if VIT_BUTTONS_ENABLED
    video_vit_buttons(HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin) == GPIO_PIN_SET,
                      HAL_GPIO_ReadPin(BUTTON2_GPIO_Port, BUTTON2_Pin) == GPIO_PIN_SET);
#endif
    VisionResult_t result = {0};
    bool received = xQueuePeek(results, &result, 0) == pdTRUE;
    ChassisStatus link = Chassis_Status();
    VideoControl_Update(&control, received ? &result : NULL, HAL_GetTick(), &link);
    VideoControl_Send(&control.command);
    debug_log_control(&control);
    tick += pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    if (osDelayUntil(tick) != osOK) tick = osKernelGetTickCount();
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartLogTask */
/**
* @brief Function implementing the myLogTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLogTask */
void StartLogTask(void *argument)
{
  /* USER CODE BEGIN StartLogTask */
  (void)argument;
  debug_log_run();
  osThreadExit();
  /* USER CODE END StartLogTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void MT9V034_OnCaptureEvent(void)
{
  if (myCaptureTaskHandle != NULL)
  {
    (void)osThreadFlagsSet(myCaptureTaskHandle, CAPTURE_EVENT_FLAG);
  }
}

/* USER CODE END Application */

