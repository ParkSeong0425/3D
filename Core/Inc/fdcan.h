/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fdcan.h
  * @brief   This file contains all the function prototypes for
  *          the fdcan.c file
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
#ifndef __FDCAN_H__
#define __FDCAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern FDCAN_HandleTypeDef hfdcan1;

extern FDCAN_HandleTypeDef hfdcan2;

extern FDCAN_HandleTypeDef hfdcan3;

/* USER CODE BEGIN Private defines */
/* CAN3 진단판 (12/23) : fdcan.c 만 적고 CLI CAN3 은 보기만 */
typedef struct {
    uint32_t tx;            /* 보내기 칸에 넣은 수 (넣음 = 아직 상대가 받았다는 뜻은 아님) */
    uint32_t tx_fail;       /* 보내기 칸이 꽉 차서 못 넣은 수 */
    uint32_t rx;            /* 받은 프레임 수 (어느 보드든) */
    uint32_t restart;       /* 멈춰서 다시 켠 수 */
    uint32_t on_fail;       /* 켜기 실패 수 */
    uint32_t tec;           /* 보내기 오류 셈 (128 = Passive, 256 = BusOff) */
    uint32_t rec;           /* 받기 오류 셈 */
    uint32_t last_error;    /* 마지막 오류 번호 1 ~ 6 (3 = 아무도 안 받아 줌), 0 = 없었음 */
    uint32_t passive;       /* 1 = 오류 많음 (통신은 됨) */
    uint32_t bus_off;       /* 1 = 스스로 끊음 → CAN3_Check 가 다시 켬 */
} CAN3_INFO;
/* USER CODE END Private defines */

void MX_FDCAN1_Init(void);
void MX_FDCAN2_Init(void);
void MX_FDCAN3_Init(void);

/* USER CODE BEGIN Prototypes */
int CAN_On(FDCAN_HandleTypeDef *can);                                                   /* CAN 켜기. 성공 1 / 실패 0 */
void CAN3_Check(void);                                                                  /* (Event_Task) CAN3 오류 보기 + 멈췄으면 다시 켜기 */
extern volatile CAN3_INFO can3;                                                         /* CAN3 진단판 (보기만) */
int Send_to_Reader(FDCAN_HandleTypeDef *can, uint32_t id, uint8_t *data, uint32_t len);   /* 프레임 1개 보내기 */
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __FDCAN_H__ */

