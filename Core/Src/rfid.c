/*
 * rfid.c : 시딩월 카드 (렉 1 ~ 4 리더 4개, CAN) — 카드 변수 · 판단은 전부 여기 (다른 파일은 함수 부르기 · 읽기만)
 *
 *  Rfid_Save(can, sw, data)    (CAN 인터럽트) 리더 대답 → 카드 있음 / 없음 · 번호 · CommQueue 에 'U'
 *  card_on(rack)               카드 번호가 읽혔으면 1                ← 램프 Y
 *  card_out()                  카드가 2초 넘게 없는 렉 번호 (0 = 다 있음) ← 규칙 2 멈춤 (event.c, 12/24)
 *  card_notice_off()           시딩월 알림 끔                        ← 시작 버튼 · 규칙 2 저절로 풀기
 *  Rfid_Check()                (Rfid_Timer 0.5초) 리더에 'C' 묻기 + 2초 넘게 없으면 그 렉 알림 (RUN 까지)
 *  Rfid_check_text(b, size)    프로토콜 글자 UT_1_…&UU_2_…           ← R 대답 · UT · UU
 *  Rfid_event_text()           (Comm_Task) 'U' 받으면 PC 로 UT · UU (cmd.c CMD_Event 가 부름)
 *  Rfid_Init()                 (켤 때 한 번) CAN 켜기 → 바로 묻기 → 0.5초 타이머
 *
 *  선 (CAN) 마다 리더 둘 : 스위치 1 · 2 → CAN ID = 200 + 스위치 (201 · 202). 물음도 대답도 그 ID. 선이 달라서 같은 번호를 써도 안 겹침
 *   어느 선 · 스위치가 어느 렉인지 = 아래 Rfid_Order 한 곳 [현장] (12/23)
 */
#include <string.h>
#include <stdio.h>
#include "rfid.h"
#include "fdcan.h"
#include "net.h"
#include "save.h"
#include "debug.h"
#include "flag.h"
#include "main.h"
#include "cmsis_os2.h"
#include "comm.h"               /* CARD_MS 묻는 간격 · SENSOR_MS 카드 없음 확정 (만재와 같음) */

#define UID_LEN       7         /* 카드 번호 7칸 */
#define RACK_COUNT    4         /* 리더 수 = 렉 수 */

/* ── 리더 ↔ 렉 (Rfid_Order 가 적음, CLI RFID 는 보기만) ── */
uint8_t card_can[RACK_COUNT + 1];                                   /* [렉] CAN 선 번호 1 · 2 (0 = 리더 없음) */
uint8_t card_switch[RACK_COUNT + 1];                                /* [렉] 리더 스위치 번호 */

static int order;                                                   /* Rfid_Order 에서 지금 몇 번째 줄 = 렉 번호 */

/* 한 줄 = 렉 하나 : CAN 선 can 의 스위치 sw 번 리더. 렉 번호 = 몇 번째 줄인지 */
static void rfid_port(int can, int sw)
{
    if (order >= RACK_COUNT) return;        /* 다섯째 줄부터는 안 씀 */
    order++;
    card_can[order] = can;
    card_switch[order] = sw;
}

/* [현장] 카드 리더 순서 : 위에서부터 렉 1 · 2 · 3 · 4. 현장 선이 다르면 줄만 위아래로 옮김 (켤 때 한 번, app_freertos.c Start_Event_Task) */
void Rfid_Order(void)
{
    order = 0;
    /* 렉 1 */ rfid_port(2, 1);             /* CAN1 · 스위치 1 */
    /* 렉 2 */ rfid_port(1, 1);             /* CAN2 · 스위치 1 */
    /* 렉 3 */ rfid_port(2, 2);             /* CAN1 · 스위치 2 */
    /* 렉 4 */ rfid_port(1, 2);             /* CAN2 · 스위치 2 */
}

/* ── 카드 변수 (전부 여기, [렉 1 ~ 4], [0] 안 씀) ── */
static volatile int card_ok[RACK_COUNT + 1] = { 0, 1, 1, 1, 1 };   /* 지금 카드 있음 1 / 없음 0 (처음 = 있음, 켜면 첫 대답에 바로 실제 값) */
static uint8_t uid[RACK_COUNT + 1][UID_LEN];                        /* 카드 번호 */
static volatile int out[RACK_COUNT + 1];                            /* 카드 없음 연속 횟수 (0.5초마다 +1, 4 = 2초) */
volatile int card_miss[RACK_COUNT + 1];                             /* 리더가 연달아 대답 안 한 횟수 (대답 오면 0) */
volatile uint32_t card_rx[RACK_COUNT + 1];                          /* 리더 대답 수 (0 = 켠 뒤 한 번도 없음 = 리더 안 닮) */
int card_1;                     /* 시딩월 이탈 알림 중 (2초 넘게 없음) : 비트 0 = 렉1 · 비트 1 = 렉3. HMI RUN 이 지움 (manjae_1 과 같은 모양) */
int card_2;                     /*                                       비트 0 = 렉2 · 비트 1 = 렉4 */


/* 카드 번호 적기 : 0000000 이면 없음. 번호는 늘 새로 적음 / PC 알림 (CommQueue 'U' → UT · UU) 은 있음 ↔ 없음 바뀔 때만.
   인터럽트 안에서도 넣을 수 있게 기다림 0 */
static void card_write(int rack, const uint8_t *data)
{
    int on = (data[0] > 0);                     /* 번호 있음 1 / 0000000 = 없음 0 */
    uint8_t task_copy = PC_CARD;                /* 주문서 : 카드 바뀜 */

    memcpy(uid[rack], data, UID_LEN);
    if (on == card_ok[rack]) return;            /* 있음 · 없음 그대로 */
    card_ok[rack] = on;
    osMessageQueuePut(CommQueueHandle, &task_copy, 0, 0);
}

/* (CAN 인터럽트, fdcan.c) 리더 대답 7바이트 : 온 선 · 스위치로 렉 찾기 → 살아 있음 + 번호 적기. 표에 없는 리더는 버림 */
void Rfid_Save(int can, int sw, uint8_t *data)
{
    for (int rack = 1; rack <= RACK_COUNT; rack++) {
        if (card_can[rack] == can && card_switch[rack] == sw) {
            card_miss[rack] = 0;
            card_rx[rack]++;
            card_write(rack, data);
        }
    }
}

/* 그 렉 카드 번호가 정말 읽혔으면 1 / 아니면 0 → 램프 Y (리더를 껐거나 없으면 0 = 노랑 끔) */
int card_on(int rack)
{
    if (rack < 1 || rack > RACK_COUNT) return 0;
    return uid[rack][0] > 0;
}

/* 규칙 2 (12/24) 카드가 2초 넘게 없는 렉 번호 (여럿이면 앞 렉) / 0 = 다 있음 → event.c card_event (멈춤 걸기 · 풀기) · btn_run
   카드가 다시 읽히면 바로 0 (card_ok 는 인터럽트가 적음). 켠 뒤 한 번도 대답 없는 리더 = 안 단 것 → 안 봄 (Rfid_Check 알림과 같은 기준) */
int card_out(void)
{
    for (int rack = 1; rack <= RACK_COUNT && rack <= save.fs.rack_channel; rack++)
        if (card_rx[rack] > 0 && card_ok[rack] == 0 && out[rack] >= SENSOR_MS / CARD_MS) return rack;
    return 0;
}

/* 시딩월 알림 끔 (시작 버튼 · 저절로 풀기) : 화면 · 램프 알림만 */
void card_notice_off(void)
{
    card_1 = 0;
    card_2 = 0;
}

/* (Rfid_Timer 0.5초) 리더 4개에 'C' 묻기 → 카드 없음 2초 (4번 연속) 면 그 렉 알림 한 번
   한 선에 리더가 둘이라 "보내기 실패" 로는 하나 빠진 걸 모름 → 리더마다 대답을 셈 : 2초 대답 없으면 0000000 받은 것처럼 = 없음 */
void Rfid_Check(void)
{
    uint8_t cmd = 'C';
    uint8_t none[UID_LEN] = {0};

    for (int rack = 1; rack <= RACK_COUNT; rack++) {
        if (card_miss[rack] < SENSOR_MS / CARD_MS) card_miss[rack]++;
        if (card_miss[rack] >= SENSOR_MS / CARD_MS) card_write(rack, none);         /* 대답 없음 : 선 빠짐 · 리더 꺼짐 · 스위치 다름 */

        if (card_can[rack] == 1) Send_to_Reader(&hfdcan1, 200 + card_switch[rack], &cmd, 1);
        if (card_can[rack] == 2) Send_to_Reader(&hfdcan2, 200 + card_switch[rack], &cmd, 1);

        if (card_ok[rack]) { out[rack] = 0; continue; }                             /* 카드 있음 : 처음부터 */
        out[rack]++;
        if (out[rack] == SENSOR_MS / CARD_MS && card_rx[rack] > 0) {                /* 2초 없음 (== 라서 한 번만). 리더를 아직 안 단 렉은 알림 없음 */
            if (rack == 1) card_1 |= 1;
            if (rack == 3) card_1 |= 2;
            if (rack == 2) card_2 |= 1;
            if (rack == 4) card_2 |= 2;
            Log_Debug(LOG_CARD_OUT);
        }
    }
}

/* 프로토콜 글자 : UT_1_A1B1C1D1A2B2C2&UU_2_00000000000000&… (T = 카드 번호 읽힘, U = 없음) — R 대답 · UT · UU 가 같이 씀
   렉 수 (FS 의 렉 개수) 만큼 이어 붙임 : 4개 = 79글자 (12/23, 전엔 렉 1 · 2 만) */
void Rfid_check_text(char *b, int size)
{
    const char *sep = "";                       /* 렉 사이 글자 : 첫 렉은 없음, 다음부터 & */
    int len = 0;                                /* 지금까지 쓴 글자 수 */

    b[0] = 0;
    for (int rack = 1; rack <= RACK_COUNT && rack <= save.fs.rack_channel && len < size; rack++) {
        char on = 'U';

        if (card_on(rack)) on = 'T';
        len += snprintf(b + len, size - len, "%sU%c_%d_%02X%02X%02X%02X%02X%02X%02X", sep, on, rack,
                        uid[rack][0], uid[rack][1], uid[rack][2], uid[rack][3], uid[rack][4], uid[rack][5], uid[rack][6]);
        sep = "&";
    }
}

/* (Comm_Task) 'U' 받으면 PC 로 UT_1_…&UU_2_… (cmd.c CMD_Event 가 부름) */
void Rfid_event_text(void)
{
    char b[96];                                 /* 렉 4개 = 79글자 */

    Rfid_check_text(b, sizeof(b));
    send_event(b);
}

/* 켤 때 한 번 : CAN 켜기 → 바로 한 번 묻기 → 0.5초 타이머 */
void Rfid_Init(void)
{
    CAN_On(&hfdcan1);                               /* CAN1 켜기 (리더 둘) */
    CAN_On(&hfdcan2);                               /* CAN2 켜기 (리더 둘) */
    Rfid_Check();                                   /* 바로 한 번 묻기 */
    osTimerStart(Rfid_TimerHandle, CARD_MS);         /* 0.5초마다 Rfid_Check */
}
