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
#include "run.h"
#include "usart.h"      /* UART4_Start (터치 화면 받기) */
#include "cli.h"
#include "net.h"
#include "fram.h"
#include "event.h"
#include "save.h"
#include "status.h"
#include "manjae.h"
#include "buzzer.h"
#include "rfid.h"
#include "lamp.h"       /* Lamp_Order (램프 순서, 12/23) */
#include "hmi.h"
#include "cmd.h"
#include "alarm.h"
#include "flag.h"
#include "a_motor.h"    /* AM_Read */
#include "t_motor.h"    /* TM_Read (틸트 TL57, 12/02) */
#include "fdcan.h"      /* CAN_On · hfdcan3 (만재 · 램프 보드, 12/23) */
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
/* Definitions for Event_Task */
osThreadId_t Event_TaskHandle;
const osThreadAttr_t Event_Task_attributes = {
  .name = "Event_Task",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 512 * 4
};
/* Definitions for Motor_Task */
osThreadId_t Motor_TaskHandle;
const osThreadAttr_t Motor_Task_attributes = {
  .name = "Motor_Task",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 512 * 4
};
/* Definitions for Comm_Task */
osThreadId_t Comm_TaskHandle;
const osThreadAttr_t Comm_Task_attributes = {
  .name = "Comm_Task",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 1024 * 4
};
/* Definitions for Bus_Task */
osThreadId_t Bus_TaskHandle;
const osThreadAttr_t Bus_Task_attributes = {
  .name = "Bus_Task",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 512 * 4
};
/* Definitions for Motor_B_Task */
osThreadId_t Motor_B_TaskHandle;
const osThreadAttr_t Motor_B_Task_attributes = {
  .name = "Motor_B_Task",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 512 * 4
};
/* Definitions for MoveQueue */
osMessageQueueId_t MoveQueueHandle;
const osMessageQueueAttr_t MoveQueue_attributes = {
  .name = "MoveQueue"
};
/* Definitions for CommQueue */
osMessageQueueId_t CommQueueHandle;
const osMessageQueueAttr_t CommQueue_attributes = {
  .name = "CommQueue"
};
/* Definitions for EventQueue */
osMessageQueueId_t EventQueueHandle;
const osMessageQueueAttr_t EventQueue_attributes = {
  .name = "EventQueue"
};
/* Definitions for MoveQueueB */
osMessageQueueId_t MoveQueueBHandle;
const osMessageQueueAttr_t MoveQueueB_attributes = {
  .name = "MoveQueueB"
};
/* Definitions for BusQueue */
osMessageQueueId_t BusQueueHandle;
const osMessageQueueAttr_t BusQueue_attributes = {
  .name = "BusQueue"
};
/* Definitions for Manjae_Timer */
osTimerId_t Manjae_TimerHandle;
const osTimerAttr_t Manjae_Timer_attributes = {
  .name = "Manjae_Timer"
};
/* Definitions for Rfid_Timer */
osTimerId_t Rfid_TimerHandle;
const osTimerAttr_t Rfid_Timer_attributes = {
  .name = "Rfid_Timer"
};
/* Definitions for Uart2Lock */
osMutexId_t Uart2LockHandle;
const osMutexAttr_t Uart2Lock_attributes = {
  .name = "Uart2Lock"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void Board_Read(void);   /* Bus_Task : 6대 읽기 → 칠판 → Motor A · B 초인종 (12/10) */
/* USER CODE END FunctionPrototypes */

void Start_Event_Task(void *argument);
void Start_Motor_Task(void *argument);
void Start_Comm_Task(void *argument);
void Start_Bus_Task(void *argument);
void Start_Motor_B_Task(void *argument);
void Callback_Manjae_Timer(void *argument);
void Callback_Rfid_Timer(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of Uart2Lock */
  Uart2LockHandle = osMutexNew(&Uart2Lock_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */

  /* Create the timer(s) */
  /* creation of Manjae_Timer */
  Manjae_TimerHandle = osTimerNew(Callback_Manjae_Timer, osTimerOnce, NULL, &Manjae_Timer_attributes);

  /* creation of Rfid_Timer */
  Rfid_TimerHandle = osTimerNew(Callback_Rfid_Timer, osTimerPeriodic, NULL, &Rfid_Timer_attributes);

  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of MoveQueue */
  MoveQueueHandle = osMessageQueueNew (2, sizeof(MOVE), &MoveQueue_attributes);

  /* creation of CommQueue */
  CommQueueHandle = osMessageQueueNew (8, sizeof(uint8_t), &CommQueue_attributes);

  /* creation of EventQueue */
  EventQueueHandle = osMessageQueueNew (8, sizeof(uint8_t), &EventQueue_attributes);

  /* creation of MoveQueueB */
  MoveQueueBHandle = osMessageQueueNew (2, sizeof(MOVE), &MoveQueueB_attributes);

  /* creation of BusQueue */
  BusQueueHandle = osMessageQueueNew (8, sizeof(uint32_t), &BusQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Event_Task */
  Event_TaskHandle = osThreadNew(Start_Event_Task, NULL, &Event_Task_attributes);

  /* creation of Motor_Task */
  Motor_TaskHandle = osThreadNew(Start_Motor_Task, NULL, &Motor_Task_attributes);

  /* creation of Comm_Task */
  Comm_TaskHandle = osThreadNew(Start_Comm_Task, NULL, &Comm_Task_attributes);

  /* creation of Bus_Task */
  Bus_TaskHandle = osThreadNew(Start_Bus_Task, NULL, &Bus_Task_attributes);

  /* creation of Motor_B_Task */
  Motor_B_TaskHandle = osThreadNew(Start_Motor_B_Task, NULL, &Motor_B_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Start_Event_Task */
/**
  * @brief  Function implementing the Event_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Start_Event_Task */
void Start_Event_Task(void *argument)
{
  /* USER CODE BEGIN Start_Event_Task */
    /* ── 스위치판 : [기능] 줄을 주석 처리하면 그 기능이 통째로 꺼짐 (사무실 : 리더 · 화면 · 만재 없음) ── */
    Rfid_Order();             /*      카드 리더 ↔ 렉 순서 (바꾸는 곳 = rfid.c Rfid_Order, 12/23) */
    Lamp_Order();             /*      램프 포트 ↔ 렉 순서 (바꾸는 곳 = lamp.c Lamp_Order, 12/23) */
    Rfid_Init();              /* [기능] 카드 리더 4개 (CAN 켜기 · 0.5초 묻기, 12/23 켬). 끄면 카드 늘 "있음" */
    Manjae_Order();           /*      만재 포트 ↔ 렉 순서 (바꾸는 곳 = manjae.c Manjae_Order, 12/23) */
    CAN_On(&hfdcan3);         /*     CAN3 켜기 : 만재 보드 1 · 2 + 램프 보드 101 (12/23) */
    UART4_Start();            /*      터치 화면 받기 시작 (화면을 끄려면 이 줄 + 아래 hmi_event · A_01 · HMI_Send 네 줄 같이 주석) */
    for (;;)
    {
        Event_Wait();       /* 주문 오면 바로, 없어도 20ms (버튼 · 긴급정지 · 만재가 깨움) */
        estop_event();        /* [기능] 긴급정지 */
        CAN3_Check();         /*        CAN3 오류 보기 + 멈췄으면 다시 켜기 (만재 · 램프, 12/23) */
        manjae_change();      /* [기능] 만재 센서 (CAN3 에 묻기) → PC FF · 2초 알림 */
        card_event();         /* [기능] 카드 없음 → 두 로더 멈춤 (규칙 2, 12/24). 끄면 알림만 하고 안 멈춤 */
        hmi_event();          /*        터치 버튼 (받은 버튼 처리) */
        A_01();             /*        터치 끊김 알람 (12/23 끔 : 화면이 아직 대답 안 함. 화면이 되면 꼭 다시 풀기 — JOG 중 화면이 끊기면 세우는 줄) */
        HMI_Send();           /* [기능] 터치 화면 (20ms 마다 물음). 끄면 버튼 · 화면 없음 */
        lamp_event();         /* [기능] 타워램프 (CAN3) */
    }
  /* USER CODE END Start_Event_Task */
}

/* USER CODE BEGIN Header_Start_Motor_Task */
/**
* @brief Function implementing the Motor_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Motor_Task */
void Start_Motor_Task(void *argument)
{
  /* USER CODE BEGIN Start_Motor_Task */
    for (;;)
    {
         Motor_Run(1);       /* 로더 A : 주문 올 때까지 잠 → 하나 실행 (원점 / MI · MO · PO) → 꺼냄 (run.c). B 는 Motor_B_Task 에 Motor_Run(2) */
    	//osDelay(1000);                     /* (11/26 osDelay(1000) 은 지움 : Motor_Run 이 큐에서 잠들어서 CPU 안 잡음. 끄려면 이 줄 주석 + osDelay(1000) 다시) */
    }
  /* USER CODE END Start_Motor_Task */
}

/* USER CODE BEGIN Header_Start_Comm_Task */
/**
* @brief Function implementing the Comm_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Comm_Task */
void Start_Comm_Task(void *argument)
{
  /* USER CODE BEGIN Start_Comm_Task */
    Save_Init();            /*        FRAM 읽기 (설정 · 좌표) — 맨 먼저 */
    Manjae_Load();          /*        만재 쓰는 포트 · 극성 (CLI DI8 SET 으로 바꿔 둔 것, 없으면 기본값, 12/23) */
    NET_Init();             /* [기능] PC 이더넷 켜기 */
    //while ((A_Y.miss || A_TILT.miss || A_X.miss || B_Y.miss || B_TILT.miss || B_X.miss)   /* [틸트끔] 이 줄을 풀면 아래 while 한 줄은 지움 */
    while ((A_Y.miss || A_X.miss || B_Y.miss || B_X.miss)
           && osKernelGetTickCount() < MOTOR_BOOT_MS) osDelay(MOTOR_MS);   /*        모터 6대가 칠판에 대답할 때까지 (드라이브 켜짐 · 속도 맞춤 끝, 12/10) */
    btn_run();            /*        켤 때 = 시작 버튼 누른 것처럼 → 원점 (FRAM 읽은 뒤라 여기) */
    for (;;)
    {
        CMD_Event();        /*        PC 알림 주문 기다림 (오면 바로, 없어도 1ms) → FF · UT · PPAUSE · 알람 보냄 */
        CLI_Run();          /* [기능] 노트북 CLI (UART1) */
        REG_FRAM();         /*        1초마다 Y 높이 · X 위치 → FRAM (켤 때 겹쳐 있나, run.c) */
        NET_Run();          /* [기능] PC 명령 받기 (2500 · 58080 · 50001) */
        CMD_Done();         /*        완료응답 AI · AO · EO (ANS_1 승인까지 1초마다) */
    }
  /* USER CODE END Start_Comm_Task */
}

/* USER CODE BEGIN Header_Start_Bus_Task */
/**
* @brief Function implementing the Bus_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Bus_Task */
void Start_Bus_Task(void *argument)
{
  /* USER CODE BEGIN Start_Bus_Task */
    uint32_t tick;      /* 다음 박자 시각 */

    AM_BaudInit();      /* [듀얼] 켤 때 AIM 4대 속도 115200 확인 · 안 됐으면 바꿈 (a_motor.c) */
    tick = osKernelGetTickCount();
    for (;;)
    {
        Board_Read();       /* [기능] 6대 읽기 → 칠판 → Motor A · B 초인종 (아래) */
        Alarm_Drive();      /* [기능] 칠판 보고 알람 (alarm.c) */
        tick += MOTOR_MS;   /*        다음 박자까지 잠 (그동안 Motor A · B · CLI 가 열쇠 잡고 명령) */
        if (osDelayUntil(tick) == osErrorParameter) tick = osKernelGetTickCount();   /* 이미 늦음 (대답 없는 모터) → 지금부터 */
    }
  /* USER CODE END Start_Bus_Task */
}

/* USER CODE BEGIN Header_Start_Motor_B_Task */
/**
* @brief Function implementing the Motor_B_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Motor_B_Task */
void Start_Motor_B_Task(void *argument)
{
  /* USER CODE BEGIN Start_Motor_B_Task */
    for (;;)
    {
         Motor_Run(2);       /* 로더 B : 주문 올 때까지 잠 → 하나 실행 (MI · MO · PO) → 꺼냄 (run.c, 원점은 A 태스크) */
    	//osDelay(1000);
    }
  /* USER CODE END Start_Motor_B_Task */
}

/* Callback_Manjae_Timer function */
void Callback_Manjae_Timer(void *argument)
{
  /* USER CODE BEGIN Callback_Manjae_Timer */
	/* 안 씀 (12/24) : 만재 2초는 칸마다 따로 세려고 manjae.c 가 직접 셈 (manjae_change → Manjae_Timer_2s). 이 타이머는 시작하는 곳이 없음 */
  /* USER CODE END Callback_Manjae_Timer */
}

/* Callback_Rfid_Timer function */
void Callback_Rfid_Timer(void *argument)
{
  /* USER CODE BEGIN Callback_Rfid_Timer */
	Rfid_Check();
  /* USER CODE END Callback_Rfid_Timer */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* (Bus_Task) 칠판 한 바퀴 : 6대에게 한 번씩 물어 칠판에 적고 (못 받으면 다음 바퀴에), 다 적으면 Motor A · B 초인종 */
static void Board_Read(void)
{
    for (uint8_t id = 1; id <= Dual_ID; id++) {
        //if (id == 2 || id == 5) TM_Read(id);          /* 틸트 = TL57 → A_TILT · B_TILT [틸트끔] 이 줄을 풀면 아래 한 줄은 지움 */
        if (id == 2 || id == 5) continue;               /* 틸트는 안 물음 → 틸트 알람 04 · 07 안 남 */
        else AM_Read(id);                               /* X · Y = AIM 4대 → A_Y … B_X */
    }
    osThreadFlagsSet(Motor_TaskHandle, BOARD_NEW);      /* 도착 확인 (Arrive) 이 새 값을 봄 */
    osThreadFlagsSet(Motor_B_TaskHandle, BOARD_NEW);
}

/* USER CODE END Application */

