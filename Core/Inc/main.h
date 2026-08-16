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
#define ROLE4_Pin GPIO_PIN_13
#define ROLE4_GPIO_Port GPIOC
#define LED3_Pin GPIO_PIN_5
#define LED3_GPIO_Port GPIOA
#define ESP_RESET_Pin GPIO_PIN_6
#define ESP_RESET_GPIO_Port GPIOA
#define RS485_RX_Pin GPIO_PIN_0
#define RS485_RX_GPIO_Port GPIOB
#define RS485_DE_Pin GPIO_PIN_1
#define RS485_DE_GPIO_Port GPIOB
#define RS485_TX_Pin GPIO_PIN_2
#define RS485_TX_GPIO_Port GPIOB
#define PONG_Pin GPIO_PIN_11
#define PONG_GPIO_Port GPIOB
#define PING_Pin GPIO_PIN_12
#define PING_GPIO_Port GPIOB
#define PING_EXTI_IRQn EXTI4_15_IRQn
#define LED2_Pin GPIO_PIN_13
#define LED2_GPIO_Port GPIOB
#define LED1_Pin GPIO_PIN_14
#define LED1_GPIO_Port GPIOB
#define DALI1_TX_Pin GPIO_PIN_15
#define DALI1_TX_GPIO_Port GPIOB
#define DALI2_TX_Pin GPIO_PIN_9
#define DALI2_TX_GPIO_Port GPIOA
#define DALI2_RX_Pin GPIO_PIN_6
#define DALI2_RX_GPIO_Port GPIOC
#define DALI1_RX_Pin GPIO_PIN_11
#define DALI1_RX_GPIO_Port GPIOA
#define ANAHTAR3_Pin GPIO_PIN_12
#define ANAHTAR3_GPIO_Port GPIOA
#define DALI3_RX_Pin GPIO_PIN_15
#define DALI3_RX_GPIO_Port GPIOA
#define DALI3_TX_Pin GPIO_PIN_0
#define DALI3_TX_GPIO_Port GPIOD
#define ANAHTAR4_Pin GPIO_PIN_1
#define ANAHTAR4_GPIO_Port GPIOD
#define ANAHTAR2_Pin GPIO_PIN_3
#define ANAHTAR2_GPIO_Port GPIOD
#define ANAHTAR1_Pin GPIO_PIN_3
#define ANAHTAR1_GPIO_Port GPIOB
#define ROLE1_Pin GPIO_PIN_4
#define ROLE1_GPIO_Port GPIOB
#define ROLE2_Pin GPIO_PIN_5
#define ROLE2_GPIO_Port GPIOB
#define ROLE3_Pin GPIO_PIN_9
#define ROLE3_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
