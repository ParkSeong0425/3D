/*
 * manjae.h : 만재 센서 16칸 (변수 · 판단은 manjae.c 한 곳)
 *
 *  Created on: Oct 1, 2026
 *      Author: HWNOT
 */

#ifndef INC_MANJAE_H_
#define INC_MANJAE_H_

#include <stdint.h>

/* 묻는 간격 MANJAE_MS · 만재 확정 시간 SENSOR_MS (2초) 는 comm.h */

extern int manjae_1;                        /* 만재 알림 중 (2초 넘게 만재) : 비트 0 = 렉1 · 비트 1 = 렉3. 읽기만, 지우기는 manjae_notice_off */
extern int manjae_2;                        /*                                  비트 0 = 렉2 · 비트 1 = 렉4 */

/* 만재 보드 한 장 (12/23) : [1] · [2] = 보드 번호. 원본 · 횟수는 CAN 인터럽트, use · detect 는 Manjae_Set 만 적음. CLI DI8 은 보기만 */
typedef struct {
    uint8_t  raw;       /* 보드가 보낸 그대로 (비트 0 ~ 7 = 포트 1 ~ 8) */
    uint8_t  use;       /* 정해 둔 포트 (비트 1 = 센서 있음, CLI DI8 SET · FRAM) */
    uint8_t  plugged;   /* 스스로 찾은 꽂힌 포트 (1초 넘게 1 이었음). 재부팅 · CLI DI8 CLEAR 로 잊음. detect 0 일 때만 */
    uint8_t  detect;    /* 극성 : 감지했을 때 비트 값 0 또는 1 */
    int      miss;      /* 연달아 대답 안 한 횟수 (MANJAE_MISS 이상 = 끊김) */
    uint32_t rx;        /* 대답 수 (0 = 켠 뒤 한 번도 못 받음) */
    uint32_t rx_at;     /* 마지막 대답 시각 ms */
} DI8_BOARD;

extern volatile DI8_BOARD di8[3];

void Manjae_Order(void);                    /* (켤 때 한 번) [현장] 어느 보드 · 포트가 어느 렉인지 : manjae.c 한 곳 */
int  manjae_port_rack(int board, int port); /* 포트 → 렉 번호 (CLI DI8) */
int  Manjae_Set(int board, uint8_t use, uint8_t detect);   /* 쓰는 포트 · 극성 정하기 + FRAM 저장. 성공 1 / 실패 0 */
void Manjae_Load(void);                     /* (켤 때, Comm_Task) 정해 둔 것 FRAM 에서 읽기 */
char manjae_char(int rack, int dan);        /* '1' 만재 · '0' 빈칸 · '?' 그 보드가 대답 안 함 (CLI) */
int  manjae_on(int rack, int dan);         /* 지금 만재 1 */
int  manjae_2s(int rack, int dan);          /* 2초 그대로였던 만재 1 (스침 X) */
void Manjae_Save(int board, uint8_t ports); /* (CAN3 인터럽트) 만재 보드 1 · 2 대답 1바이트 */
void manjae_change(void);                   /* (Event_Task) 보드에 묻기 + 바뀌면 FF 쪽지 */
void Manjae_Timer_2s(void);                 /* (manjae_change 가 부름) 칸마다 따로 2초 → 확정 · 렉 알림 · 로그 · 부저 */
void Manjae_check_text(char *b, int size);  /* 프로토콜 글자 F_1_0001&F_2_0000 (C 대답 · FF) */
void Manjae_event_text(void);               /* (Comm_Task) 바뀌었으면 PC 로 FF */
void manjae_notice_off(int rack);           /* 만재 알림 · 칸 기억 끔 : 0 = 네 렉 다 (event.c btn_run) · 1 ~ 4 = 그 렉 (cmd.c D_렉) */
int  manjae_stop(int channel, int rack, int dan);   /* 규칙 1 멈춤 : (run.c PO) 그 칸이 2초 넘게 만재면 이 로더만 멈춤 걸기 1 / 아니면 0 (12/24) */
void manjae_clear(int channel);             /* 규칙 1 풀기 : (시작 버튼 · PC D_렉) 하던 일 이어서 (12/24) */

#endif /* INC_MANJAE_H_ */
