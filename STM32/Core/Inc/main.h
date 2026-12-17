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
#include "stm32f1xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define TRIG_BOTTOM_Pin GPIO_PIN_13
#define TRIG_BOTTOM_GPIO_Port GPIOC
#define MOTOR2_IN2_Pin GPIO_PIN_14
#define MOTOR2_IN2_GPIO_Port GPIOC
#define ECHO_BOTTOM_Pin GPIO_PIN_15
#define ECHO_BOTTOM_GPIO_Port GPIOC
#define TRIG_TOP_Pin GPIO_PIN_4
#define TRIG_TOP_GPIO_Port GPIOA
#define ECHO_TOP_Pin GPIO_PIN_5
#define ECHO_TOP_GPIO_Port GPIOA
#define MOTOR1_IN1_Pin GPIO_PIN_0
#define MOTOR1_IN1_GPIO_Port GPIOB
#define MOTOR1_IN2_Pin GPIO_PIN_1
#define MOTOR1_IN2_GPIO_Port GPIOB
#define MOTOR3_IN1_Pin GPIO_PIN_12
#define MOTOR3_IN1_GPIO_Port GPIOB
#define TRIG_LEFT_Pin GPIO_PIN_13
#define TRIG_LEFT_GPIO_Port GPIOB
#define ECHO_LEFT_Pin GPIO_PIN_14
#define ECHO_LEFT_GPIO_Port GPIOB
#define MOTOR3_IN2_Pin GPIO_PIN_15
#define MOTOR3_IN2_GPIO_Port GPIOB
#define TRIG_RIGHT_Pin GPIO_PIN_12
#define TRIG_RIGHT_GPIO_Port GPIOA
#define ECHO_RIGHT_Pin GPIO_PIN_15
#define ECHO_RIGHT_GPIO_Port GPIOA
#define MOTOR2_IN1_Pin GPIO_PIN_3
#define MOTOR2_IN1_GPIO_Port GPIOB
#define ENC4_CHA_Pin GPIO_PIN_4
#define ENC4_CHA_GPIO_Port GPIOB
#define ENC4_CHA_EXTI_IRQn EXTI4_IRQn
#define ENC4_CHB_Pin GPIO_PIN_5
#define ENC4_CHB_GPIO_Port GPIOB
#define MOTOR4_IN1_Pin GPIO_PIN_8
#define MOTOR4_IN1_GPIO_Port GPIOB
#define MOTOR4_IN2_Pin GPIO_PIN_9
#define MOTOR4_IN2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
