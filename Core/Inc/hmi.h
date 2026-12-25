/*
 * hmi.h
 *
 *  Created on: Sep 18, 2026
 *      Author: HWNOT
 */
#ifndef INC_HMI_H_
#define INC_HMI_H_

/* HMI 버튼 번호 : 기존 HMI ZIP 그대로 */

/* 메인 */
#define BTN_RUN            11   /* 화면 : 시작 */
#define BTN_STOP           12   /* 화면 : 일시정지 */

/* 수동 (JOG : 누르는 동안 움직임, 떼면 BTN_JOG_STOP) */
#define BTN_JOG_STOP        20   /* JOG 버튼 뗌 : JOG 멈춤 */
#define BTN_TILT_Lift       21
#define BTN_TILT_Right      22
#define BTN_LIFT_UP         23
#define BTN_LIFT_Down       24
#define BTN_TRAVEL_Forward  25
#define BTN_TRAVEL_Back     26

/* 설정 */
#define BTN_SOUND_OFF       31
#define BTN_RESET           32
#define BTN_MANUAL          33

#include <stdint.h>

#define HMI_OLD_4BYTE  1    /* [현장] 1 = 새 ESP v2.1 (5바이트) · 옛 ESP (4바이트, 좌우 없음 → JOG 는 늘 로더 A) 둘 다 받음 (12/23) / 0 = 새 ESP 만 */
#define HMI_RX_SIZE    32   /* 받은 원본을 남겨 두는 칸 */

/* 화면 통신 진단판 (12/23) : hmi.c · usart.c 만 적고 CLI HMI 는 보기만 */
typedef struct {
    uint32_t tx;                /* 보내기 시작한 수 */
    uint32_t tx_done;           /* 선으로 다 나간 수 (UART4 보내기 끝 인터럽트) */
    uint32_t tx_fail;           /* 앞 글 보내는 중이라 못 보낸 수 */
    uint32_t rx_ok;             /* 맞는 대답 수 */
    uint32_t rx_bad;            /* 틀린 대답 수 */
    uint32_t rx_old;            /* 그중 옛 ESP 모양 (4바이트) */
    uint32_t line_err;          /* 선 오류 수 (잡음 · 틀 오류 · 넘침) */
    uint32_t start_fail;        /* 받기 다시 켜기 실패 수 */
    uint16_t len;               /* 마지막에 받은 길이 */
    uint8_t  rx[HMI_RX_SIZE];   /* 마지막에 받은 원본 */
    uint16_t bad_len;           /* 마지막 틀린 대답 길이 */
    uint8_t  bad[HMI_RX_SIZE];  /* 마지막 틀린 대답 원본 */
    uint8_t  button;            /* 마지막으로 누른 버튼 번호 (0 = 아직 없음) */
    uint8_t  side;              /* 좌우 : '1' 좌측 = 로더 A · '0' 우측 = 로더 B */
} HMI_INFO;

extern volatile HMI_INFO hmi_info;
extern const uint8_t *const hmi_tx;             /* 보내는 27바이트 (보기만) */

void HMI_Send(void);                           /* (Event_Task) 20ms 마다 상태 글자 = ESP 에 질문 */
void HMI_Receive(uint8_t *rx, uint16_t size);   /* (UART4 인터럽트) ESP 대답 → 살아 있음 + 버튼이 바뀌었으면 EventQueue */
extern volatile int hmi_miss;                   /* 물었는데 대답 없는 횟수 (alarm.c A_01 : 3번 = 알람 01) */
void HMI_Manual(int button);                    /* 수동 JOG (21~26 누름 · 20 뗌) : 수동 모드 아니면 안 움직임 */

#endif
