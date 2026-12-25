/*
 * lamp.h : 타워램프 4개 (렉 1 ~ 4, CAN3 램프 보드 DO24)
 */
#ifndef INC_LAMP_H_
#define INC_LAMP_H_

#include "main.h"

#define LAMP_OFF    0       /* 램프 보드 숫자 그대로 */
#define LAMP_ON     1
#define LAMP_BLINK  2       /* 0.5초 켬 / 0.5초 끔 (보드가 깜빡임) */

#define LAMP_CAN_ID 101     /* 램프 보드 : 100 + 스위치 번호 1 */

/* 램프 보드 대답 (12/23) : lamp.c 만 적고 CLI CAN3 은 보기만 */
typedef struct {
    uint32_t count;     /* "받았다" (0x06) 수 */
    uint32_t at;        /* 마지막 시각 ms */
    int      lost;      /* 1 = LAMP_LOST_MS 넘게 대답 없음 */
} LAMP_ACK;

extern volatile LAMP_ACK lamp_ack;

/* (CAN3 인터럽트) 램프 보드가 받았다고 함 */
void Lamp_Ack(void);

/* (켤 때 한 번) [현장] 램프 보드 어느 포트가 어느 렉인지 : lamp.c 한 곳 */
void Lamp_Order(void);

/* 램프 시험 (CLI LAMP TEST) : 'R' · 'G' · 'Y' · 'A' 전부 · 'O' 전부 끔 / 0 = 시험 끝. 서 있을 때만. 성공 1 / 안 됨 0 */
int Lamp_Test(char color);

/* 시험 중이면 시험 색으로 덮어씀 (lamp_alarm · lamp_home 이 이 뒤라 알람 · 원점이 더 우선) */
void lamp_test_show(void);

/* 긴급정지 / 알람 : R 만 깜박, G 끔 (앞에서 정한 것을 덮어씀) */
void lamp_alarm(void);

/* 원점 : 네 렉 R · G 만 깜박 (맨 끝, Y 는 카드대로) */
void lamp_home(void);

/* 만재 · 시딩월 : 알림 중인 렉의 R 깜빡 */
void lamp_manjae(void);

/* PC 램프 명령 글자 LL_렉_램프_모드시간&… 풀어서 저장 : 맞으면 1 / 틀리면 0 (cmd.c 가 부름) */
int Lamp_Cmd(char *s);

/* PC 램프 기억 전부 지우기 (net.c : PC 접속 순간) */
void Lamp_Clear(void);

/* 평소 : PC 가 LL 로 정한 대로 (어느 포트로 와도, 없으면 끔), 카드 읽힌 렉 Y 는 늘 켬 */
void lamp_tcp(void);

/* 정한 램프를 램프 보드로 한 번에 보냄 (lamp_event 맨 끝) */
void Lamp_Send(void);

#endif
