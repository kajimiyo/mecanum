/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MOTOR2_IN1_Pin GPIO_PIN_0
#define MOTOR2_IN1_GPIO_Port GPIOC
#define MOTOR2_IN2_Pin GPIO_PIN_1
#define MOTOR2_IN2_GPIO_Port GPIOC
#define OLED_SCL_Pin GPIO_PIN_2
#define OLED_SCL_GPIO_Port GPIOC
#define OLED_SDA_Pin GPIO_PIN_3
#define OLED_SDA_GPIO_Port GPIOC
#define BUZZER_Pin GPIO_PIN_4
#define BUZZER_GPIO_Port GPIOA
#define I2C2_RST_Pin GPIO_PIN_2
#define I2C2_RST_GPIO_Port GPIOB
#define I2C2_DRDY_Pin GPIO_PIN_12
#define I2C2_DRDY_GPIO_Port GPIOB
#define MOTOR3_IN2_Pin GPIO_PIN_13
#define MOTOR3_IN2_GPIO_Port GPIOB
#define MOTOR3_IN1_Pin GPIO_PIN_14
#define MOTOR3_IN1_GPIO_Port GPIOB
#define MOTOR4_IN1_Pin GPIO_PIN_6
#define MOTOR4_IN1_GPIO_Port GPIOC
#define MOTOR4_IN2_Pin GPIO_PIN_7
#define MOTOR4_IN2_GPIO_Port GPIOC
#define LED_Pin GPIO_PIN_1
#define LED_GPIO_Port GPIOD
#define SPI1_INT_Pin GPIO_PIN_4
#define SPI1_INT_GPIO_Port GPIOD
#define SPI1_CS_Pin GPIO_PIN_5
#define SPI1_CS_GPIO_Port GPIOD
#define MOTOR1_IN2_Pin GPIO_PIN_5
#define MOTOR1_IN2_GPIO_Port GPIOB
#define MOTOR1_IN1_Pin GPIO_PIN_9
#define MOTOR1_IN1_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
extern I2C_HandleTypeDef hi2c2;

extern LPTIM_HandleTypeDef hlptim2;

extern SPI_HandleTypeDef hspi1;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim14;
extern TIM_HandleTypeDef htim15;
extern TIM_HandleTypeDef htim16;
extern TIM_HandleTypeDef htim17;

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
