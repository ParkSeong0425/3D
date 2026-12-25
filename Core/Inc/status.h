/*
 * status.h : 기계 상태 (FSM, 11/16) — 로봇은 한 대 → 상태도 하나. 지금 무슨 상황인지 state.now 글자 하나만 보면 됨
 *
 *   state.now 글자
 *    'I' 초기상태   켠 직후 · RESET 뒤               → 시작 누르면 'H'
 *    'H' 원점중     원점 가는 중                      → 끝나면 'W' / 못 가면 'A' (알람 10)
 *    'W' 대기       서 있음                           → PC MI · MO · PO 오면 'R'
 *    'R' 운전       MI · MO · PO 하는 중              → 끝나면 'W' (AI · EO 는 PC 승인 때, AO 는 'R' 그대로)
 *    'S' 멈춤       시작 기다림 (why = 이유)          → 시작 누르면 전 상태 (prev)
 *    'M' 수동       JOG (대기 · 초기상태에서만)        → 수동 버튼 누르면 전 상태 (prev)
 *    'E' 긴급정지   버튼 눌림                          → 풀면 'A'
 *    'A' 알람       알람 01 ~ 12                       → RESET 하면 'I'
 *
 *   어디서 바뀌는지는 status.c 맨 위 표
 */
#ifndef INC_STATUS_H_
#define INC_STATUS_H_

#include <stdint.h>         /* uint32_t (FSM.wait_start, 12/12) */

/* 상태 한 묶음 (전엔 status · pause_why · pause_rack · run_rack · estop · manual · alarm_no 7개 변수) */
typedef struct {
    char now;       /* 지금 상태 글자 (위 표) */
    char prev;      /* 멈춤 'S' · 수동 'M' 전 상태 : 풀면 여기로 돌아감 */
    char why;       /* 멈춘 이유 ('S' 일 때) : 'M' 일시정지 · 'F' 만재 · 'T' 틸트 · 'S' 시딩월(카드 없음) */
    int  alarm;     /* 알람 번호 01 ~ 12 (0 = 없음) */
} STATE;

extern volatile STATE state;

/* 로더 하나 상태 (듀얼 11/27) : 로더마다 글자 하나 + 단. 기계 전체 (원점 · 알람 · 긴급정지) 는 위 state
    'I' 원점중   원점 가는 중
    'W' 대기     800 에 서 있음 (MI 끝 → PO · MO 받음)
    'R' 대기     20 입고 대기 (상대가 800 에 있음)
    CMD_MI · CMD_MO · CMD_PO   그 명령으로 움직이는 중 (run.h, 11/30)
    'T' 틸트     PO 쏟는 중 (방어벽 : 상대는 기다림)         → PC 에는 'R'
    'O' EO 끝    빈 채로 렉 앞 (MI 만 받음, PO · MO 는 NAK)  → PC 에는 'W'
    일시정지 · 멈춤 · 알람은 로더 글자 없음 → 기계 전체 state (위) 로 (11/30 줄임) */
typedef struct {
    int  now_doing; /* 위 글자 또는 CMD_MI · CMD_MO · CMD_PO (두 글자라 int, 11/30) */
    int  rack;      /* PO · MO 하는 렉 (1 ~ 4, 0 = 없음) */
    int  col;       /* PO · MO 하는 열 (1 ~ 4, 0 = 없음) */
    int  dan;       /* PO · MO 하는 단 (1 ~ 4, 0 = 없음) */
    int  moving;    /* 1 = 움직이는 중 (찜 = 지금 자리 → 점 way_now → … → 끝) / 0 = 서 있음 (칠판 자리 = 그 점). Check_Pass_and_Wait 가 적음 */
    int  way_now;   /* 움직이는 중 : 지금 가는 점 번호 (run.c way_x · way_y) (12/12 토막 찜) */
    int  way_n;     /*               점 개수 → 상대 Check_Safe_Wall 이 토막마다 봄 */
    uint32_t wait_start;   /* 길 막혀 기다리기 시작한 시각 ms (0 = 안 기다림) → 상대가 길 고를 때 "저 로더도 갈 수 있는 길" 을 먼저 고름 (12/12) / 'O' 일 때 = 쏟기 끝난 시각 (먼저 끝난 로더가 먼저 MI, 12/24) */
    int  go_x, go_y;       /* 지금 가려는 목표 mm (상대가 그 경우의 수를 볼 때) */
    char pause;     /* 이 로더만 멈춤 (12/24 규칙 1) : 'F' 만재 · 0 = 안 멈춤. 기계 전체 멈춤은 위 state 'S'. 걸기 = event.c manjae_stop / 풀기 = HMI 시작 · PC D_렉 · 알람 */
} FSM;

extern volatile FSM dual_roder[3];   /* [1] A · [2] B (CLI y1 · y2 번호), [0] 안 씀 */

int  Motor_Stop(void);                   /* 문 2 : 1 = 모터 움직이면 안 됨 (긴급정지 'E' · 알람 'A'). 모터 움직임 함수 맨 앞 */
void Pause_Set(int rack, char why);      /* 멈춤 걸기 (운전 · 대기에서) : 'S' + 이유 + PC PPAUSE + 부저 + 로그 (렉 0 = 모두) */
void Pause_Clear(void);                  /* 멈춤 풀기 : 전 상태로 + 부저 끔 + 로그 → 정지선에서 이어서 */
void Pause_Wait(void);                   /* 정지선 : 멈춤 'S' 이 풀릴 때까지 기다림 (run.c MO) */
void Status_Text(char *b, int size);     /* PC C 대답 글자 S_1_W&S_2_R… */
void Status_PC(void);                    /* (Comm_Task) 멈췄으면 PC 로 PPAUSE: 이유 */
#endif
