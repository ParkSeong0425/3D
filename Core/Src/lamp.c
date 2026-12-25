/*
 * lamp.c  : 타워램프 4개 (렉마다 하나, 적 · 녹 · 황)
 *
 *  램프 보드 = 3DS_DO24 한 장 (CAN3 250k, 스위치 1 = CAN ID 101, 12/23. 전엔 메인 보드 OUT 1 ~ 8 핀)
 *   어느 포트가 어느 렉인지 = 아래 Lamp_Order 한 곳 [현장]
 *   보내는 글 = 8바이트, 바이트 하나 = 포트 하나 = 적 + 녹 × 4 + 황 × 16 (색마다 0 끔 · 1 켬 · 2 깜빡)
 *   깜빡 (2) 은 램프 보드가 함 : 0.5초 켬 / 0.5초 끔 하나뿐, 램프마다 순서가 따로라 엇갈릴 수 있음. 보드는 0.5초마다만 새로 켬
 *   원점 (천천히) 은 메인 보드가 켬 · 끔을 번갈아 보냄 (lamp_home)
 *
 *  램프 하나 = Lamp_R · Lamp_G · Lamp_Y (렉, 켬 · 끔 · 깜빡) 한 줄. lamp[렉][색] 칸에 적어 두고, 맨 끝에 Lamp_Send 가 한 번에 보냄 (순서 = event.c lamp_event)
 */
#include "lamp.h"
#include "fdcan.h"          /* hfdcan3 · Send_to_Reader (CAN3 램프 보드) */
#include "event.h"
#include "status.h"
#include "manjae.h"
#include "net.h"
#include "rfid.h"
#include "run.h"
#include "save.h"
#include "comm.h"           /* LAMP_MS 다시 보내기 · LAMP_LOST_MS · LAMP_TEST_MS */
#include "debug.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>

#define LAMP_COUNT    4     /* 타워램프 수 = 렉 수 */
#define RED           0     /* lamp[렉][색] 의 색 칸 */
#define GREEN         1
#define YELLOW        2

static uint8_t lamp[LAMP_COUNT + 1][3];     /* 지금 켤 램프 [렉 1 ~ 4][색] : LAMP_OFF · LAMP_ON · LAMP_BLINK ([0] 안 씀) */
static uint8_t rack_port[LAMP_COUNT + 1];   /* [렉] 램프 보드 포트 번호 (0 = 램프 없음) */

/* 한 줄 = 램프 보드 포트 port 가 rack 렉 램프 */
static void lamp_port(int port, int rack) { rack_port[rack] = port; }

/* [현장] 램프 선 순서 : 현장 선이 다르면 맨 뒤 렉 번호만 서로 바꿈 (켤 때 한 번, app_freertos.c Start_Event_Task) */
void Lamp_Order(void)
{
    lamp_port(1, 1);                        /* 포트 1 = 렉 1 */
    lamp_port(2, 2);                        /* 포트 2 = 렉 2 */
    lamp_port(3, 3);                        /* 포트 3 = 렉 3 */
    lamp_port(4, 4);                        /* 포트 4 = 렉 4 */
}

/* 램프 하나 : mode = LAMP_ON 켬 · LAMP_OFF 끔 · LAMP_BLINK 깜빡.  예) Lamp_R(3, LAMP_ON) = 렉 3 빨강 켬 */
static void Lamp_R(int rack, int mode) { lamp[rack][RED]    = mode; }
static void Lamp_G(int rack, int mode) { lamp[rack][GREEN]  = mode; }
static void Lamp_Y(int rack, int mode) { lamp[rack][YELLOW] = mode; }

/* 긴급정지 · 알람 : 램프 전부 R 만 깜빡 (0.5초), G 는 끔 (PC 연결 중에도). Y 는 안 건드림 = 카드대로
   12/23 사용자 : 일시정지 때 R 깜빡은 뺌 / 12/24 : 만재는 그 렉만 R 깜빡 (lamp_manjae)
   램프 보드는 램프마다 깜빡 순서를 따로 기억해서 네 개가 엇갈릴 수 있음 → 처음 LAMP_SYNC_MS 는 다 켜서 순서를 맞춘 뒤 깜빡 */
void lamp_alarm(void)
{
    static uint32_t start_at;               /* 알람이 시작된 시각 */
    static int on;                          /* 1 = 알람 중 */

    if (Motor_Stop() == 0) { on = 0; return; }
    if (on == 0) { on = 1; start_at = osKernelGetTickCount(); }

    for (int rack = 1; rack <= LAMP_COUNT; rack++) {
        Lamp_R(rack, LAMP_BLINK);
        Lamp_G(rack, LAMP_OFF);
        if (osKernelGetTickCount() - start_at < LAMP_SYNC_MS) Lamp_R(rack, LAMP_ON);
    }
}

/* 원점 중 : 네 렉 다 R · G 를 같이 천천히 (LAMP_HOME_MS 켬 / 끔, 맨 끝에 불러서 앞에서 정한 R · G 를 덮어씀). Y 는 안 건드림 = 카드대로
   깜빡 (2) 을 안 보내고 여기서 켬 · 끔을 한 글로 보냄 → 여덟 개가 늘 같이 켜지고 꺼짐 (12/23)
   원점 전(RESET 뒤 · 켜자마자 RUN 기다림)은 평소 램프 → 정말 원점 갈 때만 */
void lamp_home(void)
{
    uint8_t now = LAMP_OFF;                 /* 이번 박자 : 켬 / 끔 */

    if (state.now == 'H') {
        if (osKernelGetTickCount() / LAMP_HOME_MS % 2 == 0) now = LAMP_ON;
        for (int rack = 1; rack <= LAMP_COUNT; rack++) {
            Lamp_R(rack, now);
            Lamp_G(rack, now);
        }
    }
}

/* 만재 : 알림 중인 렉만 R 깜빡 (2초 넘게 만재 → 시작 버튼 · PC D_렉 까지). PC 연결 중에도 켬 (12/24 사용자)
   G · Y 는 안 건드림. 카드 없음은 R 을 안 켬 (그 렉 Y 가 꺼짐) */
void lamp_manjae(void)
{
    if (manjae_1 & 1) Lamp_R(1, LAMP_BLINK);    /* 렉 1 */
    if (manjae_2 & 1) Lamp_R(2, LAMP_BLINK);    /* 렉 2 */
    if (manjae_1 & 2) Lamp_R(3, LAMP_BLINK);    /* 렉 3 */
    if (manjae_2 & 2) Lamp_R(4, LAMP_BLINK);    /* 렉 4 */
}

/* PC 램프 명령 : [렉][색] ([0] 안 씀) */
static uint8_t tcp_mode[LAMP_COUNT + 1][3];     /* 0 끔, 1 켬, 2 깜빡 (LAMP_… 와 같은 숫자) */
static uint32_t tcp_end[LAMP_COUNT + 1][3];     /* 끝나는 시각, 0 = 계속 */

/* PC 램프 명령 저장 : 렉 1~4, 색 0~2, 모드 0~2, 시간 초 (0 = 계속) */
static void Lamp_Tcp(int rack, int color, int mode, int sec)
{
    tcp_mode[rack][color] = mode;

    if (sec > 0) tcp_end[rack][color] = osKernelGetTickCount() + sec * 1000;
    else         tcp_end[rack][color] = 0;
}

/* PC 램프 기억 전부 지우기 (net.c : 2500 접속 · 끊김 순간) → 다시 연결하면 꺼진 상태에서 PC 가 LL 로 새로 정함 */
void Lamp_Clear(void)
{
    memset(tcp_mode, 0, sizeof(tcp_mode));
    memset(tcp_end, 0, sizeof(tcp_end));
}

/* PC 램프 명령 (cmd.c 가 부름) : LL_렉_램프_모드시간&L_렉_램프_모드시간…
   렉(컨트롤러 ID) 한 글자 '1'~':' (1~10), 램프 한 글자 '1'~'@' (1~16 : 1 적 · 2 녹 · 3 황), 모드 '0' 끔 '1' 켬 '2' 깜빡, 시간 '0'~'l' = 0~60초 ('0' = 계속)
   렉 번호 = 그 렉 램프. 우리한테 없는 렉 · 램프 (4 ~ 16) 는 그 묶음만 건너뜀 (12/23). 글자가 맞으면 1 / 틀리면 0 (앞 묶음은 이미 켜짐) */
int Lamp_Cmd(char *s)
{
    char *p = s + 1;                        /* 첫 L 건너뜀 → "L_1_1_25&L_1_2_31" */
    char rack, color, mode, sec;            /* 전부 한 글자 ('0' 을 빼면 숫자) */

    for (;;) {                                                                      /* 묶음 하나씩 */
        if (sscanf(p, "L_%c_%c_%c%c", &rack, &color, &mode, &sec) != 4) return 0;   /* 못 읽음 */
        if (rack < '1' || rack > ':' || color < '1' || color > '@' ||
            mode < '0' || mode > '2' || sec < '0' || sec > 'l') return 0;           /* 프로토콜 범위 밖 */
        if (rack - '0' <= LAMP_COUNT && color <= '3') Lamp_Tcp(rack - '0', color - '1', mode - '0', sec - '0');
        p = strchr(p, '&');                 /* 다음 & */
        if (p == NULL) return 1;            /* 더 없음 → 다 맞음 */
        p++;
    }
}

/* PC 가 정한 램프 하나 : 시간 지나면 끔 */
static uint8_t tcp_lamp(int rack, int color)
{
    if (tcp_end[rack][color] > 0 && osKernelGetTickCount() - tcp_end[rack][color] < 0x80000000) {
        tcp_mode[rack][color] = 0;          /* 시간 끝 */
        tcp_end[rack][color] = 0;
    }
    return tcp_mode[rack][color];
}

/* 평소 램프 : PC 가 LL 로 정한 대로 (2500 · 58080 어느 포트로 와도, 12/23). 온 명령이 없으면 끔. 카드가 읽힌 렉의 Y 는 늘 켬
   2500 이 연결되거나 끊기는 순간 LL 기억을 지움 (net.c) → 전부 끔에서 다시. 58080 · 50001 은 연결 · 끊김만으로는 램프가 안 바뀜 */
void lamp_tcp(void)
{
    for (int rack = 1; rack <= LAMP_COUNT; rack++) {
        Lamp_R(rack, tcp_lamp(rack, RED));
        Lamp_G(rack, tcp_lamp(rack, GREEN));
        Lamp_Y(rack, tcp_lamp(rack, YELLOW));
        if (card_on(rack)) Lamp_Y(rack, LAMP_ON);       /* 카드 번호 읽힘 (리더 없는 렉 = PC 가 정한 대로) */
    }
}

/* ── 램프 시험 (CLI LAMP TEST, 12/23) ── */
static volatile char test_color;            /* 0 = 시험 안 함 / 'R' 'G' 'Y' 'A'(전부) 'O'(끔) */
static volatile uint32_t test_at;           /* 시작한 시각 */

/* 1 = 서 있음 : 대기 · 초기상태 · 수동이고 두 로더 다 안 움직임 */
static int stopped(void)
{
    if (state.now == 'W' || state.now == 'I' || state.now == 'M') return dual_roder[1].moving == 0 && dual_roder[2].moving == 0;
    return 0;
}

int Lamp_Test(char color)
{
    if (color && stopped() == 0) return 0;  /* 운전 · 원점 · 알람 중엔 안 함 (끝내기 0 은 늘 됨) */
    test_at = osKernelGetTickCount();
    test_color = color;
    return 1;
}

void lamp_test_show(void)
{
    if (test_color == 0) return;
    if (stopped() == 0 || osKernelGetTickCount() - test_at >= LAMP_TEST_MS) {   /* 움직임 · 알람 시작 또는 시간 끝 → 평소로 */
        test_color = 0;
        return;
    }
    for (int rack = 1; rack <= LAMP_COUNT; rack++) {        /* 맞으면 1 = LAMP_ON, 아니면 0 = LAMP_OFF */
        Lamp_R(rack, test_color == 'R' || test_color == 'A');
        Lamp_G(rack, test_color == 'G' || test_color == 'A');
        Lamp_Y(rack, test_color == 'Y' || test_color == 'A');
    }
}

/* ── 램프 보드 대답 ── */
volatile LAMP_ACK lamp_ack;

/* (CAN3 인터럽트, fdcan.c) 램프 보드가 명령을 받을 때마다 0x06 을 돌려줌 */
void Lamp_Ack(void)
{
    lamp_ack.count++;
    lamp_ack.at = osKernelGetTickCount();
    lamp_ack.lost = 0;
}

/* 램프 보드로 보내기 (lamp_event 맨 끝) : 바뀌면 바로, 안 바뀌어도 LAMP_MS 마다 (보드가 껐다 켜져도 다시 켜지게)
   LAMP_LOST_MS 넘게 받았다고 안 하면 끊김 + 로그 한 번 (계속 보내기는 함 → 살아나면 바로 켜짐) */
void Lamp_Send(void)
{
    static uint8_t last[8];                 /* 지난번 보낸 8바이트 */
    static uint32_t sent_at;                /* 지난번 보낸 시각 */
    uint8_t data[8] = {0};                  /* 포트 1 ~ 8 (5 ~ 8 = 끔) */
    uint32_t ack_at = lamp_ack.at;          /* 마지막 대답 시각 (지금 시각보다 먼저 읽음 : 사이에 대답이 와도 안 어긋나게) */

    if (lamp_ack.lost == 0 && osKernelGetTickCount() - ack_at > LAMP_LOST_MS) {
        lamp_ack.lost = 1;
        Log_Debug(LOG_LAMP_NONE);
    }

    for (int rack = 1; rack <= LAMP_COUNT; rack++)      /* 렉 램프 → 그 포트 칸 */
        if (rack_port[rack]) data[rack_port[rack] - 1] = lamp[rack][RED] + lamp[rack][GREEN] * 4 + lamp[rack][YELLOW] * 16;

    if (memcmp(data, last, sizeof(data)) == 0 && osKernelGetTickCount() - sent_at < LAMP_MS) return;    /* 그대로 */
    if (Send_to_Reader(&hfdcan3, LAMP_CAN_ID, data, sizeof(data)) == 0) return;                         /* 못 보냄 : 다음 바퀴에 다시 */
    memcpy(last, data, sizeof(last));
    sent_at = osKernelGetTickCount();
}
