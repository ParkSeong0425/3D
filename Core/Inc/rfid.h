/*
 * rfid.h : 시딩월 카드 (변수 · 판단은 rfid.c 한 곳)
 */

#ifndef INC_RFID_H_
#define INC_RFID_H_

#include "main.h"
#include "cmsis_os.h"

extern int card_1;                  /* 시딩월 이탈 알림 중 (2초 넘게 없음) : 비트 0 = 렉1 · 비트 1 = 렉3. 읽기만, 지우기는 card_notice_off */
extern int card_2;                  /*                                       비트 0 = 렉2 · 비트 1 = 렉4 */
extern volatile int card_miss[5];       /* [렉] 리더가 연달아 대답 안 한 횟수 (CLI RFID) */
extern volatile uint32_t card_rx[5];    /* [렉] 리더 대답 수 (CLI RFID) */

extern uint8_t card_can[5];             /* [렉] CAN 선 번호 1 · 2 (0 = 리더 없음) */
extern uint8_t card_switch[5];          /* [렉] 리더 스위치 번호 (CAN ID = 200 + 이것) */

void Rfid_Order(void);                      /* (켤 때 한 번) [현장] 어느 선 · 스위치가 어느 렉인지 : rfid.c 한 곳 */
void Rfid_Init(void);                      /* 켤 때 : CAN 켜기 + 0.5초 묻기 시작 */
void Rfid_Save(int can, int sw, uint8_t *data);   /* (CAN 인터럽트) 리더 대답 */
int  card_on(int rack);                     /* 카드 번호가 읽혔으면 1 / 아니면 0 (리더 끔 · 없음 = 0) */
int  card_out(void);                        /* 규칙 2 : 카드가 2초 넘게 없는 렉 번호 1 ~ 4 / 0 = 다 있음 (12/24) */
void card_notice_off(void);                 /* 시딩월 알림 끔 (event.c btn_run · card_event) */
void Rfid_Check(void);                    /* (Rfid_Timer 0.5초) 묻기 + 2초 없음 알림 */
void Rfid_check_text(char *b, int size);    /* 프로토콜 글자 UT_1_…&UU_2_… (R 대답 · UT · UU) */
void Rfid_event_text(void);                 /* (Comm_Task) 'U' 받으면 PC 로 UT · UU */

#endif
