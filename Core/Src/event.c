/*
 * event.c : Event_Task 가 부르는 블록 모음 (위에서부터 = 스위치판 app_freertos.c Start_Event_Task 순서)
 *           여기는 "무엇을 어떤 순서로" 만 보임. 속 내용은 그 일의 주인 파일에 (12/24 정리)
 *
 *  Event_Wait     주문 기다림 (최대 20ms) → 꺼내 둠
 *  estop_event    긴급정지 눌림 · 풀림
 *  card_event     규칙 2 : 카드 없음 → 두 로더 다 멈춤 · 풀기
 *  hmi_event      꺼내 둔 버튼 하나 → 블록 한 줄
 *    btn_run        시작 : 원점 / 멈춤 풀기 (규칙 1 · 2). 켤 때 원점도
 *    btn_manual     수동 켜기 · 끄기
 *  lamp_event     램프 (아래로 갈수록 우선)
 *
 *  속 내용 : 만재 manjae.c (규칙 1 멈춤 manjae_stop 은 run.c PO 가 부름) · 카드 rfid.c · 멈춤 status.c
 *            알람 alarm.c · JOG hmi.c · 원점 문 run.c · 램프 lamp.c
 */

#include "event.h"
#include "hmi.h"
#include "rfid.h"
#include "run.h"
#include "status.h"
#include "manjae.h"
#include "lamp.h"
#include "alarm.h"
#include "a_motor.h"
#include "buzzer.h"
#include "flag.h"
#include "save.h"           /* FS 옵션 넷째 (카드 읽히면 저절로 풀기, 규칙 2) */
#include "cmsis_os.h"
#include "comm.h"           /* HMI_MS : 주문 없을 때 한 바퀴 간격 = 화면 물음 박자 (주문이 오면 바로) */

static uint8_t button;      /* Event_Wait 가 꺼내 둔 주문서 (HMI 버튼 · 긴급정지 'E', 0 = 없음) → hmi_event 가 씀 */


/* ======================= 1. Event_Task 블록 ======================= */

/* 주문 기다림 : 오면 바로, 없어도 20ms (기다리는 동안 잠 = CPU 안 씀) */
void Event_Wait(void)
{
    button = 0;
    osMessageQueueGet(EventQueueHandle, &button, NULL, HMI_MS);
}

/* 긴급정지 : 핀을 직접 읽음 (접점이 떨려도 한 번만) / 눌림 → 'E' (알람 09), 풀림 → Y 해제 + 'A' (RESET → 시작 으로 원점) */
void estop_event(void)
{
    int pressed = (HAL_GPIO_ReadPin(ESTOP_GPIO_Port, ESTOP_Pin) == GPIO_PIN_SET);

    if (pressed == 0 && state.now == 'E') { AM_EStop(0); state.now = 'A'; }   /* 풀림 (한 번) : 알람으로 */
    if (pressed == 1 && state.now == 'E') return;                              /* 눌린 채 : 이미 함 */
    if (pressed == 1) A_09();                                                  /* 눌림 (한 번) : 세우기 + 'E' + 번호 + PC + 부저 */
}

/* 규칙 2 : 카드 없는 렉이 하나라도 있으면 두 로더 다 목표까지 간 뒤 멈춤. 일시정지 'M' 중이면 이유를 안 바꿈 */
void card_event(void)
{
    int rack = card_out();                                          /* 카드 없는 렉 (0 = 다 있음) */

    if (rack && (state.now == 'W' || state.now == 'R')) Pause_Set(rack, 'S');                      /* 멈춤 */
    if (rack == 0 && state.now == 'S' && state.why == 'S' && save.fs.option[3] == 1) {             /* 옵션 1 : 카드가 읽히면 저절로 풀기 (0 = 시작 버튼) */
        card_notice_off();
        Pause_Clear();
    }
}

// option event 함수를 만들어서 x 의 L R 센서 인식을 하면 그 지점을 엔코더 리셋 하는 함수를 만들어 볼까 함
// 그거랑 이제 틸팅에러, 시딩월 자동 해제 옵션, 이외에 내가 하려던 옵션이 있으면 넣눈 방식으로 하는게 맞아

// safe event 도 그냥 여기서 하자 손 닿으면 GPIO 1  1 ->0 으로 바뀌는 순간 명령 받아도 ok


/* 터치 버튼 : 꺼내 둔 것 하나 → 블록 한 줄 */
void hmi_event(void)
{
    switch (button)
    {
    case BTN_RUN:            btn_run();             break;   /* 원점 / 멈춤 풀기 */
    case BTN_STOP:           Pause_Set(0, 'M');     break;   /* 일시정지 : 카드 없음과 같은 동작 (이동은 끝까지 · 안 쏟음 · MI 는 W 까지, 12/24) */
    case BTN_RESET:          Alarm_Clear();         break;   /* 무엇이든 처음으로 → 'I' */
    case BTN_MANUAL:         btn_manual();          break;   /* 수동 켜기 / 끄기 */
    case BTN_SOUND_OFF:      Buzzer_Off();          break;   /* 음소거 (다음 일시정지 · 알람 때 다시 켜짐) */
    case BTN_JOG_STOP:                                       /* JOG 뗌 · 21 ~ 26 누름 : 수동일 때만 */
    case BTN_TILT_Lift:
    case BTN_TILT_Right:
    case BTN_LIFT_UP:
    case BTN_LIFT_Down:
    case BTN_TRAVEL_Forward:
    case BTN_TRAVEL_Back:    HMI_Manual(button);    break;
    default:                 break;                          /* 긴급정지 'E' : 깨우기만 (estop_event 가 핀 읽음) */
    }
}

/* 시작 버튼 (켤 때도 이걸로 원점 : Comm_Task) */
void btn_run(void)
{
    MOVE home = { CMD_I };                                          /* 원점 주문 (나머지 칸 0) */

    Buzzer_Off();                                                   /* 부저 끔 */
    manjae_notice_off(0);                                           /* 만재 알림 끔 + 치운 칸 기억 지움 (네 렉 다) */
    card_notice_off();                                              /* 시딩월 알림 끔 */

    if (state.now == 'M' && state.prev == 'I') btn_manual();        /* 원점 전 수동 중 → 수동 끔 ('I') */
    if (state.now == 'I') Motor_Request(home);                      /* 초기상태 → 원점 */

    if (state.now == 'S' && card_out()) Pause_Set(card_out(), 'S'); /* 규칙 2 : 카드가 아직 없음 → 안 풀림 (부저 다시) */
    else Pause_Clear();                                             /*          멈춤 → 이어서 */

    if (PO_manjae(1) == 0) manjae_clear(1);                         /* 규칙 1 : A 칸을 치웠음 → 하던 일 이어서 (아직 만재면 그대로) */
    if (PO_manjae(2) == 0) manjae_clear(2);                         /*          B */
}

/* 수동 버튼 : 'M' 이면 끔 (전 상태로) / 'W' · 'I' 면 켬 (그 밖은 안 함. 알람 중이면 먼저 RESET) */
void btn_manual(void)
{
    if (state.now == 'M') {                                         /* 끄기 : JOG 세우고 전 상태로 */
        HMI_Manual(BTN_JOG_STOP);
        state.now = state.prev;
        return;
    }
    if (state.now == 'W' || state.now == 'I') {                     /* 켜기 : 끄면 돌아갈 곳 적어 두고 */
        state.prev = state.now;
        state.now = 'M';
    }
}

/* 램프 : 아래로 갈수록 우선 (뒤 함수가 앞에서 켠 램프를 덮어씀). PC(2500) 연결 중엔 알람 · 원점만 보드, 나머지는 PC LL */
void lamp_event(void)
{
    lamp_tcp();         /* 평소 : PC LL 대로 (어느 포트로 와도, 없으면 끔), 카드 읽힌 렉 Y 는 늘 켬 */
    lamp_manjae();      /* 만재 알림 중인 렉 R 깜빡 (시작 버튼 · PC D_렉 까지, PC 연결 중에도. 12/24 사용자) */
    lamp_test_show();   /* CLI LAMP TEST 중이면 시험 색 (서 있을 때만, 1분 뒤 저절로 끝) */
    lamp_alarm();       /* 긴급정지 · 알람 = 전부 R 만 깜빡 (늘) */
    lamp_home();        /* 원점 중 : 네 렉 R · G 만 깜빡 (늘), Y 는 카드대로 */
    Lamp_Send();        /* 정한 것을 CAN3 램프 보드로 (바뀌면 바로, 아니면 0.5초마다) */
}


/* ============ 2. 인터럽트 : 태스크 깨우기만 (판단은 깨어난 태스크가) ============ */

/* 핀 인터럽트 (EXTI) : W6100 INT → Comm_Task (무슨 일인지는 net.c 가 읽음) / 긴급정지 → Event_Task (estop_event 가 핀 읽음). 인터럽트라 기다림 0 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint8_t net = PC_NET;           /* 주문서 : W6100 일 있음 (PC 글자 옴 · 접속 · 끊김) */
    uint8_t estop = EV_ESTOP;       /* 주문서 : 긴급정지 */

    if (GPIO_Pin == W610_INT_Pin) osMessageQueuePut(CommQueueHandle, &net, 0, 0);
    if (GPIO_Pin == ESTOP_Pin)    osMessageQueuePut(EventQueueHandle, &estop, 0, 0);
}
