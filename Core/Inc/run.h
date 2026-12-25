#ifndef INC_RUN_H_
#define INC_RUN_H_

#include <stdint.h>
#define CMD_I   ('I' << 8)
#define CMD_MI  (('M' << 8) | 'I')
#define CMD_MO  (('M' << 8) | 'O')
#define CMD_PO  (('P' << 8) | 'O')
#define CMD_S   (('S' << 8) | '_')

/* 모터 주문 : 무슨 명령 + PC 명령 숫자 (프로토콜 순서 그대로). cmd.c 가 채워서 Motor_Request 로 넘김 */
typedef struct {
    int cmd;                    /* CMD_MI · CMD_MO · CMD_PO · CMD_I */
    int rack, col, dan;         /* 렉 · 열 · 단 */
    int lift_speed;             /* 리프트 속도 % (X · Y) */
    int tilt_speed;             /* 틸트 속도 % */
    int delay;                  /* 동작 대기 ms (출발 전) */
    int return_delay;           /* 틸트 복귀 대기 x10ms */
    int tilt_angle;             /* 틸팅 각도 */
    int tilt_check;             /* 틸팅 검사 0 / 1 (PO 만) */
} MOVE;

int motor_basic_init(void);
/* channel = 로더 1 A (모터 1 · 2 · 3) / 2 B (모터 4 · 5 · 6) (듀얼 11/27) */
/* MI · MO · PO = threeD 모양 : 주문서는 Motor_Run 이 숫자로 풀어서 넘김 (x · y = 렉 칸 mm, 속도 %, 대기 ms) */
/* x_id · y_id · t_id = 그 로더 모터 주소 (Motor_Run 이 정함 : A 3 · 1 · 2 / B 6 · 4 · 5, 12/07) */
int MI(int channel, uint8_t x_id, uint8_t y_id, uint8_t t_id, int y, int lift_speed, int tilt_speed, int delay, int return_delay, int tilt_angle);          /* 입고 : y 높이로 입고 → 'R' (앞이 비면 800 'W') */
int MO(int channel, uint8_t x_id, uint8_t y_id, uint8_t t_id, int x, int y, int lift_speed, int tilt_speed, int delay, int return_delay, int tilt_angle);   /* 출고 : 렉 칸으로 */
int PO(int channel, uint8_t x_id, uint8_t y_id, uint8_t t_id, int rack, int x, int y, int dan, int lift_speed, int tilt_speed,
       int delay, int return_delay, int tilt_angle, int tilt_check);                                            /* 분배 : 칸으로 → 쏟기 → 'O' */
int I (void);
int E_S (void);     /* 긴급정지 */

int  Motor_Request(MOVE flag); /* 모터 문 (아무 태스크) : 큐에 넣으면 1 / 못 받으면 0 (동작 중 · 알람 · 초기화 중 MI·MO·PO) */
int  PO_manjae(int channel);    /* 그 로더가 하던 PO 의 칸이 아직 만재면 1 (HMI 시작 확인용) */
void Motor_Run(int channel);         /* (로더 channel 태스크 한 바퀴 : A Motor_Task 1 · B Motor_B_Task 2) 주문 기다림 → 하나 실행 (원점 / MI · MO · PO) → 꺼냄 */
void REG_FRAM(void);           /* (Comm_Task) 1초마다 두 로더 Y 높이 · X 위치 → FRAM (원점 끝난 뒤부터, 11/27) */

#endif
