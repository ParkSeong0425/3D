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
#include "cmsis_os2.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
/* RTOS 것들 : 진짜는 app_freertos.c (짝 헤더가 없어서 여기서 공개) → main.h 만 include 하면 어디서든 씀 */
extern osThreadId_t Event_TaskHandle;     /* Event_Task  : EventQueue 주문이 깨움 */
extern osThreadId_t Motor_TaskHandle;     /* Motor_Task  : 로더 A (모터 1 · 2 · 3) MI · MO · PO · 원점 초인종 */
extern osThreadId_t Motor_B_TaskHandle;   /* Motor_B_Task : 로더 B (모터 4 · 5 · 6) MI · MO · PO 초인종 (듀얼 11/27) */
extern osThreadId_t Comm_TaskHandle;      /* Comm_Task   : CommQueue 주문이 깨움 */
extern osTimerId_t  Manjae_TimerHandle;   /* 만재 2초 타이머 */
extern osTimerId_t  Rfid_TimerHandle;     /* 카드 0.5초 타이머 */
extern osThreadId_t Bus_TaskHandle;       /* Bus_Task    : 6대 칠판 읽기 · 알람 (MOTOR_MS 박자) */
extern osMutexId_t Uart2LockHandle;       /* 모터선 (UART2) 열쇠 : 잡은 태스크만 묻고 받음 (modbus.c line, 12/11) */
extern osMessageQueueId_t MoveQueueHandle; /* 로더 A 모터 주문 큐 1칸 (run.c Motor_Request 가 넣고 Motor_Task 가 실행 뒤 꺼냄) */
extern osMessageQueueId_t MoveQueueBHandle; /* 로더 B 모터 주문 큐 1칸 (Motor_B_Task 가 실행 뒤 꺼냄, 듀얼 11/27) */
extern osMessageQueueId_t EventQueueHandle; /* Event_Task 큐 8칸 (HMI 버튼 · 긴급정지 · 만재 인터럽트가 넣고 Event_Task 가 꺼냄) */
extern osMessageQueueId_t CommQueueHandle; /* PC 알림 큐 8칸 (manjae · rfid · net · status · alarm · W6100 EXTI 가 넣고 Comm_Task 가 꺼냄) */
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
#define X_HOME_L_Pin GPIO_PIN_13
#define X_HOME_L_GPIO_Port GPIOE
#define X_HOME_R_Pin GPIO_PIN_14
#define X_HOME_R_GPIO_Port GPIOE
#define SAFE_SENSOR_Pin GPIO_PIN_9
#define SAFE_SENSOR_GPIO_Port GPIOD
#define ESTOP_Pin GPIO_PIN_11
#define ESTOP_GPIO_Port GPIOD
#define ESTOP_EXTI_IRQn EXTI15_10_IRQn
#define BUZZER_Pin GPIO_PIN_0
#define BUZZER_GPIO_Port GPIOD
#define R_2_Pin GPIO_PIN_3
#define R_2_GPIO_Port GPIOD
#define G_2_Pin GPIO_PIN_4
#define G_2_GPIO_Port GPIOD
#define Y_2_Pin GPIO_PIN_5
#define Y_2_GPIO_Port GPIOD
#define R_1_Pin GPIO_PIN_7
#define R_1_GPIO_Port GPIOD
#define G_1_Pin GPIO_PIN_5
#define G_1_GPIO_Port GPIOB
#define Y_1_Pin GPIO_PIN_6
#define Y_1_GPIO_Port GPIOB
#define W610_RST_Pin GPIO_PIN_0
#define W610_RST_GPIO_Port GPIOE
#define W610_INT_Pin GPIO_PIN_1
#define W610_INT_GPIO_Port GPIOE
#define W610_INT_EXTI_IRQn EXTI1_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
