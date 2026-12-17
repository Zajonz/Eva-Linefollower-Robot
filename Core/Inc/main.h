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
#include "stm32g4xx_hal.h"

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
#define SENSOR10_Pin GPIO_PIN_0
#define SENSOR10_GPIO_Port GPIOF
#define SENSOR9_Pin GPIO_PIN_1
#define SENSOR9_GPIO_Port GPIOF
#define SENSOR8_Pin GPIO_PIN_0
#define SENSOR8_GPIO_Port GPIOC
#define SENSOR7_Pin GPIO_PIN_1
#define SENSOR7_GPIO_Port GPIOC
#define SENSOR6_Pin GPIO_PIN_2
#define SENSOR6_GPIO_Port GPIOC
#define SENSOR5_Pin GPIO_PIN_3
#define SENSOR5_GPIO_Port GPIOC
#define SENSOR4_Pin GPIO_PIN_0
#define SENSOR4_GPIO_Port GPIOA
#define SENSOR3_Pin GPIO_PIN_1
#define SENSOR3_GPIO_Port GPIOA
#define SENSOR2_Pin GPIO_PIN_2
#define SENSOR2_GPIO_Port GPIOA
#define SENSOR1_Pin GPIO_PIN_3
#define SENSOR1_GPIO_Port GPIOA
#define SENSOR11_Pin GPIO_PIN_6
#define SENSOR11_GPIO_Port GPIOA
#define SENSOR12_Pin GPIO_PIN_7
#define SENSOR12_GPIO_Port GPIOA
#define SENSOR14_Pin GPIO_PIN_12
#define SENSOR14_GPIO_Port GPIOB
#define SENSOR13_Pin GPIO_PIN_14
#define SENSOR13_GPIO_Port GPIOB
#define LEFT_DIR_Pin GPIO_PIN_6
#define LEFT_DIR_GPIO_Port GPIOC
#define LEFT_OFF_Pin GPIO_PIN_7
#define LEFT_OFF_GPIO_Port GPIOC
#define LEFT_PWM_Pin GPIO_PIN_8
#define LEFT_PWM_GPIO_Port GPIOC
#define LEFT_SLEEP_Pin GPIO_PIN_9
#define LEFT_SLEEP_GPIO_Port GPIOC
#define RIGHT_PWM_Pin GPIO_PIN_9
#define RIGHT_PWM_GPIO_Port GPIOA
#define RIGHT_SLEEP_Pin GPIO_PIN_10
#define RIGHT_SLEEP_GPIO_Port GPIOA
#define RIGHT_OFF_Pin GPIO_PIN_11
#define RIGHT_OFF_GPIO_Port GPIOA
#define RIGHT_DIR_Pin GPIO_PIN_15
#define RIGHT_DIR_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
