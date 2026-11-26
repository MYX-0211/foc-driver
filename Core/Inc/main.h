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
#include "stm32f4xx_hal.h"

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
#define I_A_Pin GPIO_PIN_0
#define I_A_GPIO_Port GPIOA
#define I_B_Pin GPIO_PIN_1
#define I_B_GPIO_Port GPIOA
#define V_BUS_Pin GPIO_PIN_3
#define V_BUS_GPIO_Port GPIOA
#define DRV_EN_Pin GPIO_PIN_0
#define DRV_EN_GPIO_Port GPIOB
#define DBG_MARK_Pin GPIO_PIN_1
#define DBG_MARK_GPIO_Port GPIOB
#define DBG_TX_Pin GPIO_PIN_10
#define DBG_TX_GPIO_Port GPIOB
#define DBG_RX_Pin GPIO_PIN_11
#define DBG_RX_GPIO_Port GPIOB
#define PWM_AL_Pin GPIO_PIN_13
#define PWM_AL_GPIO_Port GPIOB
#define PWM_BL_Pin GPIO_PIN_14
#define PWM_BL_GPIO_Port GPIOB
#define PWM_CL_Pin GPIO_PIN_15
#define PWM_CL_GPIO_Port GPIOB
#define PWM_AH_Pin GPIO_PIN_8
#define PWM_AH_GPIO_Port GPIOA
#define PWM_BH_Pin GPIO_PIN_9
#define PWM_BH_GPIO_Port GPIOA
#define PWM_CH_Pin GPIO_PIN_10
#define PWM_CH_GPIO_Port GPIOA
#define DRV_CAL_Pin GPIO_PIN_5
#define DRV_CAL_GPIO_Port GPIOB
#define HALL_U_Pin GPIO_PIN_6
#define HALL_U_GPIO_Port GPIOB
#define HALL_U_EXTI_IRQn EXTI9_5_IRQn
#define HALL_V_Pin GPIO_PIN_7
#define HALL_V_GPIO_Port GPIOB
#define HALL_V_EXTI_IRQn EXTI9_5_IRQn
#define HALL_W_Pin GPIO_PIN_8
#define HALL_W_GPIO_Port GPIOB
#define HALL_W_EXTI_IRQn EXTI9_5_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
