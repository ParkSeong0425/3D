/*
 * comm.h : 통신 손잡이 — 통신 시간은 여기 숫자만 고치면 됨 (쓰는 곳은 이름으로 따라옴, 다시 빌드 · 올리기)
 *
 *  모든 선 = 박자 _MS (몇 ms 마다 묻나) · 기다림 _WAIT_MS (대답 최대) · 놓침 _MISS (몇 번 연속 못 받으면 알람)
 *  알람 시간 = 박자 × 놓침
 *
 *  여기 없는 것 : 통신 속도 115200 = ioc (CubeMX) / PC 끊기 시간 = FI 7 (FRAM, PC 명령)
 *                 Modbus 고정값 MOTOR_RETRY · BUS_GAP_MS = usart.h / 이동 · 원점 알람 MOVE_MS · HOME_FAST_MS = alarm 쪽
 *  ESP 짝       : ESP v2.1 hmi.h HMI_LINK_TIMEOUT_MS 1000 (이만큼 물음이 없으면 ESP 가 버튼을 안 받음)
 *
 *  Created on: Nov 23, 2026
 */
#ifndef INC_COMM_H_
#define INC_COMM_H_

/* ── 모터 (RS485 UART2 · Modbus) : Bus_Task ── */
#define MOTOR_MS          60     /* 6대 읽기 박자 (Bus_Task osDelayUntil). 115200 에서 글 하나 ≈ 5ms × 6대 ≈ 30ms → 남는 30ms 에 Motor A · B 명령 (열쇠).
                                    한 대가 대답 없으면 그 대만 MOTOR_WAIT_MS 더 걸림 → 박자 넘으면 "지금부터" 다시 셈 (멈추지 않음) */
#define MOTOR_WAIT_MS     50     /* 읽기 대답 기다림 (보통 2ms 에 옴). 짧으면 늦은 대답이 다음 글과 부딪힘 (11/17 : 5 → 50) */
#define MOTOR_MISS        3      /* × MOTOR_MS = 180ms 대답 없음 → 그 축 A05 ~ 07 / 6대 다 A11 */
#define MOTOR_BOOT_MS     10000  /* 켠 뒤 모터 6대 대답을 기다리는 최대 시간 (넘으면 그대로 원점 → 대답 없으면 알람 10, 12/10) */
/* 쓰기 · 원점 읽기 기다림 (× MOTOR_RETRY 3번) : modbus 정리 때 MOTOR_WAIT_MS 하나로 합침 */
#define Y_RX_MS           50     /* Y (AIM) */
#define T_RX_MS           500    /* 틸트 (TL57) */
/* 모터선 열쇠 (Uart2Lock) 기다림 최대 (12/11). 보통 몇 ms (남이 글 하나 보내는 동안)
   가장 오래 쥐는 것 = 틸트 쓰기 3번 다 못 받음 ≈ 3 × 500 = 1.5초 → 두 대 몫 3초. 넘으면 그 명령 실패 0 (무한히 안 기다림) */
#define LOCK_WAIT_MS      3000

/* ── 화면 (RS485 UART4 · ESP) : Event_Task ── */
#define HMI_MS            20     /* 물음 = Event_Task 한 바퀴. X JOG 는 50ms 안에 다시 써야 계속 감 → 50 보다 작게 */
#define HMI_MISS          3      /* × HMI_MS = 60ms 대답 없음 → A01 */
#define HMI_BOOT_MS       5000   /* 켠 뒤 이 시간은 A01 안 봄 (ESP 켜지는 중 : v2.1 은 2초 쉬고 화면 켬 → 3000 이면 빠듯, 12/22) */

/* ── PC (이더넷 W6100) : Comm_Task ── */
#define NET_MS            100    /* 랜선 · FI 7 확인 주기, 빠지면 A12 */
#define MOVE_DONE_MS      1000   /* 완료응답 다시 보내기 (ANS_1 : PC 승인까지) */

/* ── 카드 리더 (CAN) : Rfid_Timer ── */
#define CARD_MS    500    /* 'C' 묻기. SENSOR_MS 보다 작게 (SENSOR_MS ÷ 이것 = 없음 횟수) */

/* ── 만재 보드 DI8 · 램프 보드 DO24 (CAN3 250k) : Event_Task (12/23) ── */
#define MANJAE_MS         100    /* 만재 보드 두 장에 'C' 묻기 */
#define MANJAE_MISS       5      /* × MANJAE_MS = 0.5초 대답 없음 → 그 보드는 "모름" (마지막 값 그대로 둠, CLI 는 ?) + 로그 */
#define LAMP_MS           500    /* 램프는 바뀌면 바로 + 안 바뀌어도 이만큼마다 다시 (램프 보드가 껐다 켜지면 다 꺼지니까) */
#define LAMP_HOME_MS      1000   /* 원점 중 빨강 · 초록 켬 / 끔 간격. 램프 보드가 0.5초마다 새로 켜서 1000 보다 작게 하면 고르지 않음 */
#define LAMP_SYNC_MS      700    /* 알람 시작 때 빨강을 다 켜 두는 시간 (램프 보드 0.5초 한 바퀴보다 길게 → 네 개가 같이 깜빡) */
#define LAMP_LOST_MS     2000   /* 램프 보드가 이만큼 "받았다" 안 하면 끊김 + 로그 (LAMP_MS 의 4번) */
#define LAMP_TEST_MS      60000  /* CLI LAMP TEST 는 이만큼 뒤 저절로 끝남 */
#define CAN3_CHECK_MS     100    /* CAN3 오류 보기 */
#define CAN3_STUCK        10     /* × CAN3_CHECK_MS = 1초 보내기 칸이 계속 꽉 참 → 껐다 켬 */
#define CAN3_RESTART_MS   1000   /* 껐다 켜기는 이만큼에 한 번만 */

/* ── 확정 (센서 · 카드 공통) ── */
#define SENSOR_MS         2000   /* 만재 · 카드 없음 : 이만큼 계속돼야 인정 (스침 막기). PC FF · UT/UU 는 바로 */

#endif /* INC_COMM_H_ */
