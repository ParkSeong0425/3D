/*
 * t_motor.h
 *
 *  Created on: Sep 11, 2026
 *      Author: HWNOT
 */
#ifndef INC_T_MOTOR_H_
#define INC_T_MOTOR_H_

#include "main.h"
#include "usart.h"      /* MOTOR (칠판 한 칸) */

/* TL57-R : UART2 RS485 */
#define TM_MAX_RPM       3000

/* 각도 변환 : 1000 pulse/rev, 웜기어 20:1 */
#define TM_PULSE           1000
#define TM_GEAR            20
#define TM_START_RPM       0
#define TM_ACC_MS          500     /* 가감속 같이 */

/* 벽 밀기 (원점 · 쏟기, TM_Wall, 12/03) */
#define TM_PUSH_MA       800    /* [현장] 벽에 닿을 때 전류 mA (평소 PA_102 = 5600) : 약할수록 걸리는 판에 살짝 닿음, 너무 약하면 가짜 벽 (알람 5) */
#define TM_PUSH_PERCENT  2       /* [현장] 벽까지 천천히 JOG 속도 % (원점 · 쏟기 마지막 구간, 12/08) */
#define TM_FAST_DEG      50      /* [현장] 쏟기 때 빠르게 갈 각도 (도, 모터 1바퀴 = 18도, 벽 약 90도). 벽보다 5 ~ 10도 작게 : 여기 전에 막히면 걸림 = 알람 04, 그 뒤는 TM_Wall 로 천천히 · 약하게 (12/08) */
#define TM_WALL_MS       10000   /* [현장] 벽 닿기 기다림 최대 ms (넘으면 실패) */
#define TM_BACK_PERCENT  5       /* [현장] 벽 → 가운데 돌아오는 속도 % (원점 · 쏟기 둘 다, 12/04) */
#define TM_ENABLE_MS     500     /* [현장] 벽에서 알람 풀고 서보 켠 뒤 다음 명령까지 ms (TM_Wall 끝, 12/03) */

/* PA_004 Run state */
#define TM_DONE          (1 << 0)
#define TM_HOMED         (1 << 1)
#define TM_RUN           (1 << 2)
#define TM_FAULT         (1 << 3)
#define TM_ENABLE        (1 << 4)

/* 기본 기능 : id = 드라이브 주소 2 (A 틸트) · 5 (B 틸트), 12/02 */
int TM_Init(uint8_t id);
int TM_Move(uint8_t id, int32_t deg, int percent);
int TM_Wall(uint8_t id, int dir, int percent, int *deg);   /* 벽까지 JOG (원점 · 쏟기, 속도 %) : 닿음 1 + *deg = 벽 각도 */
int TM_C(uint8_t id, int percent);      /* 가운데 (0도) 로 → 도착까지 (도착 1 / 실패 0) */
int TM_Stop(uint8_t id);
int TM_Jog(uint8_t id, int dir, int percent);   /* 수동 JOG : +1 왼쪽 / -1 오른쪽 (멈춤은 TM_Stop) */
int TM_AlarmReset(uint8_t id);

/* 상태 읽기 */
int TM_ReadReg(uint8_t id, uint16_t reg, uint16_t *out, uint8_t qty);   /* (디버그 · CLI) 틸트 레지스터 읽기 : qty 1 = 16bit / 2 = 32bit */
/* 위치 · 상태 = 칠판 A_TILT · B_TILT (a_motor.h, Bus_Task 가 MOTOR_MS 마다 적음). TM_Arrive 는 칠판만 봄 */
int TM_Arrive(uint8_t id, int deg);     /* deg(도) 에 도착 + 멈출 때까지 기다림 (도착 1 / 실패 0) */
int TM_Read(uint8_t id);                /* (Bus_Task) 틸트 6칸 → 칠판 (한 번만, MOTOR_WAIT_MS). 받으면 1 */


#endif /* INC_T_MOTOR_H_ */
