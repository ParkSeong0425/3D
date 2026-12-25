/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fdcan.c
  * @brief   This file provides code for the configuration
  *          of the FDCAN instances.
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
#include "fdcan.h"

/* USER CODE BEGIN 0 */
#include "rfid.h"
#include "manjae.h"
#include "lamp.h"           /* Lamp_Ack (램프 보드 받았다) */
#include "comm.h"           /* CAN3_CHECK_MS · CAN3_STUCK · CAN3_RESTART_MS */
#include "debug.h"
#include "cmsis_os2.h"

volatile CAN3_INFO can3;    /* CAN3 진단판 (CLI CAN3) */
/* USER CODE END 0 */

FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan2;
FDCAN_HandleTypeDef hfdcan3;

/* FDCAN1 init function */
void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 80;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 14;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 2;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}
/* FDCAN2 init function */
void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */

  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = ENABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 80;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 14;
  hfdcan2.Init.NominalTimeSeg2 = 2;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.StdFiltersNbr = 0;
  hfdcan2.Init.ExtFiltersNbr = 0;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */

  /* USER CODE END FDCAN2_Init 2 */

}
/* FDCAN3 init function */
void MX_FDCAN3_Init(void)
{

  /* USER CODE BEGIN FDCAN3_Init 0 */

  /* USER CODE END FDCAN3_Init 0 */

  /* USER CODE BEGIN FDCAN3_Init 1 */

  /* USER CODE END FDCAN3_Init 1 */
  hfdcan3.Instance = FDCAN3;
  hfdcan3.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan3.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan3.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan3.Init.AutoRetransmission = ENABLE;
  hfdcan3.Init.TransmitPause = DISABLE;
  hfdcan3.Init.ProtocolException = DISABLE;
  hfdcan3.Init.NominalPrescaler = 40;
  hfdcan3.Init.NominalSyncJumpWidth = 2;
  hfdcan3.Init.NominalTimeSeg1 = 14;
  hfdcan3.Init.NominalTimeSeg2 = 2;
  hfdcan3.Init.DataPrescaler = 1;
  hfdcan3.Init.DataSyncJumpWidth = 2;
  hfdcan3.Init.DataTimeSeg1 = 14;
  hfdcan3.Init.DataTimeSeg2 = 2;
  hfdcan3.Init.StdFiltersNbr = 0;
  hfdcan3.Init.ExtFiltersNbr = 0;
  hfdcan3.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN3_Init 2 */

  /* USER CODE END FDCAN3_Init 2 */

}

static uint32_t HAL_RCC_FDCAN_CLK_ENABLED=0;

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  if(fdcanHandle->Instance==FDCAN1)
  {
  /* USER CODE BEGIN FDCAN1_MspInit 0 */

  /* USER CODE END FDCAN1_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    /* FDCAN1 clock enable */
    HAL_RCC_FDCAN_CLK_ENABLED++;
    if(HAL_RCC_FDCAN_CLK_ENABLED==1){
      __HAL_RCC_FDCAN_CLK_ENABLE();
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**FDCAN1 GPIO Configuration
    PA11     ------> FDCAN1_RX
    PA12     ------> FDCAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* FDCAN1 interrupt Init */
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  /* USER CODE BEGIN FDCAN1_MspInit 1 */

  /* USER CODE END FDCAN1_MspInit 1 */
  }
  else if(fdcanHandle->Instance==FDCAN2)
  {
  /* USER CODE BEGIN FDCAN2_MspInit 0 */

  /* USER CODE END FDCAN2_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    /* FDCAN2 clock enable */
    HAL_RCC_FDCAN_CLK_ENABLED++;
    if(HAL_RCC_FDCAN_CLK_ENABLED==1){
      __HAL_RCC_FDCAN_CLK_ENABLE();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**FDCAN2 GPIO Configuration
    PB12     ------> FDCAN2_RX
    PB13     ------> FDCAN2_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* FDCAN2 interrupt Init */
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
  /* USER CODE BEGIN FDCAN2_MspInit 1 */

  /* USER CODE END FDCAN2_MspInit 1 */
  }
  else if(fdcanHandle->Instance==FDCAN3)
  {
  /* USER CODE BEGIN FDCAN3_MspInit 0 */

  /* USER CODE END FDCAN3_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    /* FDCAN3 clock enable */
    HAL_RCC_FDCAN_CLK_ENABLED++;
    if(HAL_RCC_FDCAN_CLK_ENABLED==1){
      __HAL_RCC_FDCAN_CLK_ENABLE();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**FDCAN3 GPIO Configuration
    PB3     ------> FDCAN3_RX
    PB4     ------> FDCAN3_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF11_FDCAN3;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* FDCAN3 interrupt Init */
    HAL_NVIC_SetPriority(FDCAN3_IT0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn);
  /* USER CODE BEGIN FDCAN3_MspInit 1 */

  /* USER CODE END FDCAN3_MspInit 1 */
  }
}

void HAL_FDCAN_MspDeInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  if(fdcanHandle->Instance==FDCAN1)
  {
  /* USER CODE BEGIN FDCAN1_MspDeInit 0 */

  /* USER CODE END FDCAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_FDCAN_CLK_ENABLED--;
    if(HAL_RCC_FDCAN_CLK_ENABLED==0){
      __HAL_RCC_FDCAN_CLK_DISABLE();
    }

    /**FDCAN1 GPIO Configuration
    PA11     ------> FDCAN1_RX
    PA12     ------> FDCAN1_TX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11|GPIO_PIN_12);

    /* FDCAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
  /* USER CODE BEGIN FDCAN1_MspDeInit 1 */

  /* USER CODE END FDCAN1_MspDeInit 1 */
  }
  else if(fdcanHandle->Instance==FDCAN2)
  {
  /* USER CODE BEGIN FDCAN2_MspDeInit 0 */

  /* USER CODE END FDCAN2_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_FDCAN_CLK_ENABLED--;
    if(HAL_RCC_FDCAN_CLK_ENABLED==0){
      __HAL_RCC_FDCAN_CLK_DISABLE();
    }

    /**FDCAN2 GPIO Configuration
    PB12     ------> FDCAN2_RX
    PB13     ------> FDCAN2_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12|GPIO_PIN_13);

    /* FDCAN2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(FDCAN2_IT0_IRQn);
  /* USER CODE BEGIN FDCAN2_MspDeInit 1 */

  /* USER CODE END FDCAN2_MspDeInit 1 */
  }
  else if(fdcanHandle->Instance==FDCAN3)
  {
  /* USER CODE BEGIN FDCAN3_MspDeInit 0 */

  /* USER CODE END FDCAN3_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_FDCAN_CLK_ENABLED--;
    if(HAL_RCC_FDCAN_CLK_ENABLED==0){
      __HAL_RCC_FDCAN_CLK_DISABLE();
    }

    /**FDCAN3 GPIO Configuration
    PB3     ------> FDCAN3_RX
    PB4     ------> FDCAN3_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_3|GPIO_PIN_4);

    /* FDCAN3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(FDCAN3_IT0_IRQn);
  /* USER CODE BEGIN FDCAN3_MspDeInit 1 */

  /* USER CODE END FDCAN3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/*
 * 이 파일에서 우리가 쓴 것 (USER CODE 안만. 나머지는 CubeMX 설정 : CAN1 · 2 125kbps = 170MHz ÷ 80 ÷ (1 + 14 + 2) / CAN3 250kbps = ÷ 40)
 *   CAN_On                     켜기 (켤 때 한 번 : CAN1 · 2 = rfid.c Rfid_Init / CAN3 = app_freertos.c Start_Event_Task)
 *   Send_to_Reader             프레임 1개 보내기 (리더 · 만재 보드 'C' / 램프 보드 8바이트)
 *   CAN3_Check                 (Event_Task) CAN3 오류 숫자 적기 + 끊기거나 막히면 다시 켜기 (12/23)
 *   HAL_FDCAN_RxFifo0Callback  대답 (CAN 받기 인터럽트) → rfid.c Rfid_Save / manjae.c Manjae_Save / lamp.c Lamp_Ack
 *   HAL_FDCAN_… 은 ST 드라이버 (Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_fdcan.c)
 *
 *   FDCAN1 · FDCAN2 = 카드 리더 둘씩 (스위치 1 · 2 = ID 201 · 202), 어느 렉인지는 rfid.c Rfid_Order (12/23)
 *   FDCAN3 = 만재 보드 DI8 두 장 (ID 1 · 2) + 램프 보드 DO24 한 장 (ID 101) (12/23)
 */

/* CAN 켜기 : 받을 것 정하기 → 받으면 인터럽트 → 시작 (받을 것은 멈춰 있을 때만 정할 수 있어서 시작보다 먼저)
   셋 다 되면 1 / 하나라도 안 되면 0 (앞이 실패하면 뒤는 안 함) */
int CAN_On(FDCAN_HandleTypeDef *can)
{
    int ok = HAL_FDCAN_ConfigGlobalFilter(can, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,  /* 일반 ID 프레임은 전부 받기 칸(FIFO0)으로 */
                                          FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK
          && HAL_FDCAN_ActivateNotification(can, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) == HAL_OK   /* 받기 칸에 새 프레임 → 인터럽트 → 아래 콜백 */
          && HAL_FDCAN_Start(can) == HAL_OK;                                            /* 시작 */

    if (ok == 0 && can == &hfdcan3) can3.on_fail++;                                     /* CLI CAN3 에 보임 */
    return ok;
}

/* (Event_Task) CAN3 살피기 : CAN3_CHECK_MS 마다 오류 숫자를 can3 에 적음 → 아래 셋 중 하나면 껐다 켬 (남은 보내기도 비워짐)
   ① BusOff = 오류가 쌓여 스스로 끊음 (선 H · L 닿음 · 속도 다른 보드) ② 켜기 실패 ③ 보내기 칸이 계속 꽉 참 (아무도 안 받아 줌)
   만재 · 램프 보드 쪽이 끊긴 것은 여기서 못 살림 → 그 보드 전원을 껐다 켜야 함 */
void CAN3_Check(void)
{
    static uint32_t checked_at;                 /* 지난번 본 시각 */
    static uint32_t restart_at;                 /* 지난번 다시 켠 시각 */
    static int stuck;                           /* 보내기 칸이 연달아 꽉 찬 횟수 */
    static int logged;                          /* 1 = 이번 고장은 로그 남김 (한 번만) */
    FDCAN_ProtocolStatusTypeDef st;
    FDCAN_ErrorCountersTypeDef count;

    if (osKernelGetTickCount() - checked_at < CAN3_CHECK_MS) return;
    checked_at = osKernelGetTickCount();

    /* 1. 오류 숫자 적기 (오류 번호는 읽으면 지워짐 → 여기서만 읽고 마지막 것을 남겨 둠) */
    HAL_FDCAN_GetProtocolStatus(&hfdcan3, &st);
    HAL_FDCAN_GetErrorCounters(&hfdcan3, &count);
    can3.tec     = count.TxErrorCnt;
    can3.rec     = count.RxErrorCnt;
    can3.passive = st.ErrorPassive;
    can3.bus_off = st.BusOff;
    if (st.LastErrorCode > 0 && st.LastErrorCode < FDCAN_PROTOCOL_ERROR_NO_CHANGE) can3.last_error = st.LastErrorCode;

    /* 2. 괜찮으면 끝 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) > 0) stuck = 0;
    else                                            stuck++;
    if (st.BusOff == 0 && stuck < CAN3_STUCK && hfdcan3.State == HAL_FDCAN_STATE_BUSY) {   /* BUSY = 켜져서 도는 중 */
        logged = 0;
        return;
    }

    /* 3. 껐다 켜기 (CAN3_RESTART_MS 에 한 번만) */
    if (osKernelGetTickCount() - restart_at < CAN3_RESTART_MS) return;
    restart_at = osKernelGetTickCount();
    if (logged == 0) Log_Debug(LOG_CAN3_RESTART, (int)st.BusOff, (int)can3.tec, (int)can3.last_error);
    logged = 1;
    stuck = 0;
    can3.restart++;
    HAL_FDCAN_Stop(&hfdcan3);
    CAN_On(&hfdcan3);
}

/* 리더에 프레임 1개 보내기. 성공 1 / 실패 0 (보내기 칸 3개가 다 참 = 리더가 안 받아 줌 : 선 빠짐 · 리더 꺼짐) */
int Send_to_Reader(FDCAN_HandleTypeDef *can, uint32_t id, uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef head = {0};       /* 0 = 기본값 : 일반 ID · 데이터 프레임 · 클래식 CAN */
    int ok;

    head.Identifier = id;                   /* 리더 ID (201) */
    head.DataLength = len;                  /* 글자 수 ('C' = 1). 이 HAL 은 숫자 그대로 (FDCAN_DLC_BYTES_1 = 1) */
    ok = HAL_FDCAN_AddMessageToTxFifoQ(can, &head, data) == HAL_OK;       /* 보내기 칸에 넣고 바로 돌아옴 (보내는 건 CAN 하드웨어가) */

    if (can == &hfdcan3) {                  /* CAN3 만 셈 (CLI CAN3) */
        if (ok) can3.tx++;
        else    can3.tx_fail++;
    }
    return ok;
}

/* 리더 대답 (CAN 받기 인터럽트, 이름은 ST 가 정한 것) : 받기 칸(FIFO0, 3개)이 빌 때까지 꺼내서 카드 번호면 rfid.c 로 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t it)
{
    FDCAN_RxHeaderTypeDef head;
    uint8_t data[8];
    int line = 1;                           /* 카드 리더 선 번호 : FDCAN1 = 1 · FDCAN2 = 2 */

    if (can->Instance == FDCAN2) line = 2;
    if (can->Instance == FDCAN3) {                                                      /* FDCAN3 = 만재 보드 1 · 2 (ID 1 · 2) / 램프 보드 (ID 101, 0x06 = 받았다). 대답은 다 1바이트 */
        while (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &head, data) == HAL_OK) {
            can3.rx++;
            if ((head.Identifier == 1 || head.Identifier == 2) && head.DataLength == FDCAN_DLC_BYTES_1) Manjae_Save(head.Identifier, data[0]);
            if (head.Identifier == LAMP_CAN_ID && head.DataLength == FDCAN_DLC_BYTES_1 && data[0] == 0x06) Lamp_Ack();
        }
        return;
    }

    while (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &head, data) == HAL_OK)         /* 1개 꺼냄 (비면 끝) */
        if (head.DataLength >= FDCAN_DLC_BYTES_7) Rfid_Save(line, (int)head.Identifier - 200, data);   /* 카드 번호 7바이트만. ID 201 · 202 = 스위치 1 · 2 (렉은 rfid.c Rfid_Order) */
}

/* USER CODE END 1 */
