/*
 * hmi.c : 터치패드 통신 + 수동 JOG (RUN · STOP · RESET · 음소거 · 수동 모드는 event.c hmi_event)
 *
 * 묻고 대답하기 (11/16) : STM 만 먼저 말함 → 선 위에서 안 부딪힘
 * STM -> HMI : STX '1' 'C' 작업 일시정지 알람 센서20 ETX (27바이트) — 20ms 마다 늘 (= "버튼 있어?" 질문)
 *              ESP 가 받는 값 : 작업 0~6 · 일시정지 0~4 · 알람 0~10 · 센서 0/1. 하나라도 벗어나면 ESP 가 글을 통째로 버리고 대답 안 함
 * HMI -> STM : STX '1' 버튼 좌우 ETX (5바이트, ESP v2.1 12/22) — 질문 받자마자 대답
 *              버튼 = 번호 + '0' (없으면 '0') / 좌우 = 수동 화면 "좌우 전환" : '1' 좌측 (로더 A) · '0' 우측 (로더 B)
 *              11 RUN / 12 일시정지 / 31~33 설정 = 한 번만 실려 옴 · 21~26 JOG = 누르는 동안 계속, 떼면 '0'
 *  한 바퀴 20ms = 물음 2.3ms + 대답 0.4ms + 쉼 약 17ms. 버튼 최대 늦음 = 터치 10 + 물음 20 + 3 = 약 33ms
 *
 *  HMI_Send     (Event_Task)       20ms 마다 상태 글자 (질문) + 물은 횟수 hmi_miss +1
 *  HMI_Receive  (UART4 인터럽트)   ESP 대답 → hmi_miss 0 · 버튼이 바뀌었으면 EventQueue
 *  hmi_miss     연달아 대답 없는 횟수 → alarm.c A_01 (3번 = 60ms = 알람 01)
 *  HMI_Manual   (Event_Task)       JOG : 누름 = 드라이브 JOG 시작 / 뗌 = 멈춤
 */

#include "hmi.h"
#include "usart.h"
#include "status.h"
#include "event.h"
#include "manjae.h"
#include "rfid.h"
#include "a_motor.h"
#include "t_motor.h"        /* 틸트 JOG : TM_Jog · TM_Stop (12/22) */
#include "alarm.h"
#include "save.h"
#include "main.h"
#include "cmsis_os2.h"
#include <stdint.h>

#define STX     0x02
#define ETX     0x03

/* ESP 묻는 박자 HMI_MS 는 comm.h (usart.h 가 불러 옴) */
#define JOG_PERCENT     5       /* JOG 속도 % (아주 느리게) */

volatile int hmi_miss;                  /* 물었는데 대답 없는 횟수 (HMI_Send +1 · HMI_Receive 0) → alarm.c A_01 */
volatile HMI_INFO hmi_info = { .side = '1' };   /* 진단판 (CLI HMI). side = 수동 화면에서 고른 쪽 (HMI_Receive 가 적음) : '1' 좌측 = 로더 A · '0' 우측 = 로더 B */
static uint8_t jog_id;                  /* 마지막으로 JOG 한 모터 주소 (0 = 아직 없음) : 뗄 때 이 모터를 세움 */

/* 보낼 틀 : 고정 칸은 처음부터 채워 두고, 바뀌는 칸(작업 일시정지 알람, 만재 8칸)만 매번 쓴다 */
static uint8_t tx[27] = { STX, '1', 'C',
                          '0', '0', '0',                /* 작업 / 일시정지 / 알람 */
                          '0', '0', '0', '0', '0',      /* 화면 왼쪽 칸  : 렉2 1~4단 (5단 안 씀) */
                          '0', '0', '0', '0', '0',      /* 화면 오른쪽 칸 : 렉1 1~4단 (5단 안 씀) */
                          '0', '0', '0', '0', '0',      /* 3번째 칸 : 안 씀 */
                          '0', '0', '0', '0', '0',      /* 4번째 칸 : 안 씀 */
                          ETX };
const uint8_t *const hmi_tx = tx;       /* CLI HMI 가 보는 창 */

/* 작업 칸 (ESP TaskString 번호) : 상태 하나 → 번호 하나
   0 초기상태 · 1 대기 · 2 운전 · 3 일시정지 · 5 원점설정 · 6 알람. 수동은 전 상태 그대로 (알람 칸이 "수동") */
static char hmi_task(void)
{
    char now = state.now;

    if (now == 'M') now = state.prev;                     /* 수동 : 전 상태 (대기 · 초기상태) */
    if (now == 'E' || now == 'A') return '6';         /* 알람 */
    if (now == 'H')  return '5';                            /* 원점설정 (원점 중) */
    if (now == 'I')  return '0';                            /* 초기상태 (켠 직후 · RESET 뒤, 시작 기다림) */
    if (now == 'S')  return '3';                            /* 일시정지 (멈춤) */
    if (now == 'R')   return '2';                            /* 운전 */
    if (manjae_1 || manjae_2 || card_1 || card_2) return '3';   /* 대기인데 만재 2초 넘음 · 시딩월 이탈 알림 (시작 까지) */
    if (dual_roder[1].pause || dual_roder[2].pause) return '3';   /* 만재로 멈춘 로더가 있음 (시작을 눌러도 아직 만재면 그대로, 12/24) */
    return '1';                                                 /* 대기 */
}

/* 일시정지 칸 : 0 없음, 1 시딩월(카드 없음), 2 만재, 3 틸트, 4 사용자 */
static char hmi_pause(void)
{
    if (state.now == 'S') {                     /* 멈춤이면 이유대로 */
        if (state.why == 'F') return '2';           /* 만재 */
        if (state.why == 'S') return '1';           /* 시딩월 */
        if (state.why == 'T') return '3';           /* 틸트 */
        return '4';                                 /* 사용자 */
    }
    if (card_1 || card_2)     return '1';           /* 시딩월 이탈 (RUN 까지) */
    if (manjae_1 || manjae_2) return '2';           /* 만재 2초 넘음 (RUN 까지) */
    if (dual_roder[1].pause || dual_roder[2].pause) return '2';   /* 만재로 멈춘 로더가 있음 (풀릴 때까지, 12/24) */
    return '0';
}

/* 알람 : 걸린 알람 번호 그대로 (ESP v2.1 표 hmi.cpp alarm_names 와 같음, 0 ~ 10 만)
   2 주행모터 3 리프팅 4 틸팅 5~7 이탈 9 비상정지 10 원점. 수동 모드면 1, 없으면 0. 글자 = '0' + 번호 (10 = ':')
   01 HMI 통신 · 11 모터 선 · 12 랜선 = ESP 표에 없음 → '0' (화면 : 작업 "알람" · 알람 "없음")
   ⚠ 11 이상을 보내면 ESP 가 대답을 안 해서 RESET 버튼도 안 먹음 (12/22) */
static char hmi_alarm(void)
{
    if (state.now == 'E')  return '9';             /* 비상정지 */
    if (state.now == 'M') return '1';             /* 수동 */
    if (state.alarm >= 2 && state.alarm <= 10) return '0' + state.alarm;   /* 02 ~ 10 그대로 */
    return '0';
}

/* (Event_Task) 20ms 마다 상태 글자 = ESP 에 "버튼 있어?" (바뀐 게 없어도 늘 같은 박자, ESP 는 받자마자 대답)
   버튼 · 만재로 일찍 깬 바퀴는 그냥 지나감 (20ms 안 됨) */
void HMI_Send(void)
{
    static uint32_t sent_at;                /* 지난번 물은 시각 */

    if (osKernelGetTickCount() - sent_at < HMI_MS) return;    /* 20ms 안 됨 : 칸 채우기도 안 함 */

    /* 만재 8칸 : 2초 그대로였던 값 (스침은 화면에 안 나옴, 바뀌는 2초 동안은 전 화면 그대로) */
    tx[6]  = '0' + (manjae_2s(1, 1) || manjae_2s(3, 1));      /* 왼쪽 칸 : 렉1 · 렉3 (하나라도 만재면 1, 12/23) */
    tx[7]  = '0' + (manjae_2s(1, 2) || manjae_2s(3, 2));
    tx[8]  = '0' + (manjae_2s(1, 3) || manjae_2s(3, 3));
    tx[9]  = '0' + (manjae_2s(1, 4) || manjae_2s(3, 4));

    tx[11] = '0' + (manjae_2s(2, 1) || manjae_2s(4, 1));      /* 오른쪽 칸 : 렉2 · 렉4 */
    tx[12] = '0' + (manjae_2s(2, 2) || manjae_2s(4, 2));
    tx[13] = '0' + (manjae_2s(2, 3) || manjae_2s(4, 3));
    tx[14] = '0' + (manjae_2s(2, 4) || manjae_2s(4, 4));

    tx[3]  = hmi_task();                /* 작업 */
    tx[4]  = hmi_pause();               /* 일시정지 */
    tx[5]  = hmi_alarm();               /* 알람 */

    if (UART4_Send(tx, sizeof(tx)) == 0) {          /* 앞 글 보내는 중 (20ms 마다라 거의 없음) : 다음 바퀴에 */
        hmi_info.tx_fail++;
        return;
    }
    hmi_info.tx++;
    hmi_miss++;                                    /* 물었음 : 대답 오면 HMI_Receive 가 0 (대답은 2.5ms 뒤라 여기와 안 겹침) */
    sent_at = osKernelGetTickCount();
}

/* (UART4 인터럽트) ESP 대답 : STX '1' 버튼 좌우 ETX (5바이트) 가 맞으면 → 살아 있음 + 좌우 + 버튼이 바뀐 순간만 EventQueue (기다림 0)
   버튼 = ESP 가 번호 + '0'(48) 으로 보냄 (STX 2, ETX 3 과 안 겹치게) → 48 을 빼서 진짜 번호
   JOG 는 누르는 동안 계속 실려 옴 → 바뀐 순간만. 안 실려 오면(0) = 뗌 (ESP v2.1 은 뗌 번호 20 을 안 보냄) */
void HMI_Receive(uint8_t *rx, uint16_t size)
{
    static uint8_t last;                                /* 지난 대답의 버튼 */
    uint8_t task_copy;                                  /* 주문서 : 버튼 번호 */
    int ok = 0;                                         /* 1 = 새 ESP 5바이트 맞음 */
    int old = 0;                                        /* 1 = 옛 ESP 4바이트 모양 (좌우 없음) */
    int i;

    hmi_info.len = size;                                /* 받은 원본 남기기 (CLI HMI) */
    for (i = 0; i < size; i++) hmi_info.rx[i] = rx[i];

    /* 글 찾기 : STX 부터 봄 → 앞뒤에 잡음이 붙어도 됨 (ESP 가 보내기를 켤 때 1바이트 끼면 전엔 통째로 버렸음, 12/23) */
    for (i = 0; i + 4 <= size && ok == 0 && old == 0; i++) {
        if (rx[i] == STX && rx[i + 1] == '1') {
            if (i + 5 <= size && rx[i + 4] == ETX && (rx[i + 3] == '0' || rx[i + 3] == '1')) ok = 1;
            else if (rx[i + 3] == ETX) old = 1;
            if (ok || old) rx += i;                     /* 이제 rx[0] = STX */
        }
    }

    if (old) hmi_info.rx_old++;
    if (ok == 0 && (old == 0 || HMI_OLD_4BYTE == 0)) {  /* 잡음 · 꼬임 (옛 ESP 는 HMI_OLD_4BYTE 0 이면 안 받음) */
        hmi_info.rx_bad++;
        hmi_info.bad_len = size;
        for (i = 0; i < size; i++) hmi_info.bad[i] = hmi_info.rx[i];
        return;
    }

    hmi_info.rx_ok++;
    hmi_miss = 0;                                       /* ESP 대답함 = 살아 있음 */
    if (ok) hmi_info.side = rx[3];                      /* 좌측 '1' · 우측 '0' (옛 ESP 는 좌우가 없음 → 그대로) */
    task_copy = rx[2] - '0';
    if (task_copy > 0) hmi_info.button = task_copy;     /* 마지막으로 누른 버튼 (CLI HMI) */
    if (task_copy == last) return;                      /* 전과 같음 : 한 번만 (JOG 는 누르는 동안 계속 옴) */

    if (task_copy == 0 && last >= BTN_TILT_Lift && last <= BTN_TRAVEL_Back) task_copy = BTN_JOG_STOP;   /* JOG 끊김 = 뗌 */
    last = rx[2] - '0';                                 /* 이번 버튼 기억 (뗌으로 바꾼 것 말고 받은 그대로) */
    if (task_copy != 0) osMessageQueuePut(EventQueueHandle, &task_copy, 0, 0);   /* 0 = 버튼 없음 */
}

/* 수동 JOG (Event_Task) : 드라이브 JOG 기능 그대로 (매뉴얼). 누름 = 그 방향으로 아주 느리게 / 뗌(20) = 멈춤
   수동 모드 아니면 안 함. 비상정지 · 알람은 모터 문 Motor_Stop 이 막음. 뗌 글자가 사라져도 JOG 끊김 = 뗌 (HMI_Receive) · ESP 대답 3번 없음 → 알람 01
   듀얼 (12/22) : 화면 "좌우 전환" 이 로더를 고름 — 좌측 = A (Y 1 · 틸트 2 · X 3) / 우측 = B (Y 4 · 틸트 5 · X 6) */
void HMI_Manual(int button)
{
    int add = 0;                                /* 로더 A 주소 + 0 */

    if (hmi_info.side == '0') add = 3;              /* 우측 = 로더 B : 주소 + 3 */

    /* 1. 먼저 하던 JOG 멈춤 (뗌이면 여기서 끝, 다른 버튼이면 세우고 바꿈). 상태가 바뀌었어도 세움. 못 세웠으면 새로 안 움직임 */
    if (jog_id == 2 || jog_id == 5) { if (TM_Stop(jog_id) == 0) return; }
    else if (jog_id)                { if (AM_Jog(jog_id, 0, 0) == 0) return; }

    /* 2. 누름 : 수동일 때만 */
    if (state.now == 'M') {
        switch (button)
        {
        case BTN_LIFT_UP:        jog_id = 1 + add;  AM_Jog(jog_id,  1, JOG_PERCENT);     break;   /* Y 위 */
        case BTN_LIFT_Down:      jog_id = 1 + add;  AM_Jog(jog_id, -1, JOG_PERCENT);     break;   /* Y 아래 */
        //case BTN_TILT_Lift:    jog_id = 2 + add;  TM_Jog(jog_id,  1, TM_PUSH_PERCENT); break;   /* 좌틸트 [방향] 반대로 기울면 1 과 -1 만 바꿈 [틸트끔] */
        //case BTN_TILT_Right:   jog_id = 2 + add;  TM_Jog(jog_id, -1, TM_PUSH_PERCENT); break;   /* 우틸트 [방향] [틸트끔] */
        case BTN_TRAVEL_Forward: jog_id = 3 + add;  AM_Jog(jog_id,  1, JOG_PERCENT);     break;   /* X 전진 = 먼 벽 쪽 (+) */
        case BTN_TRAVEL_Back:    jog_id = 3 + add;  AM_Jog(jog_id, -1, JOG_PERCENT);     break;   /* X 후진 = 입고대 쪽 (-) */
        }
    }
}
