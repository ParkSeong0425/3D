/*
 * manjae.c : 만재 센서 16칸 (렉 4 × 단 4) — 만재 변수 · 판단은 전부 여기 (다른 파일은 함수 부르기 · 읽기만)
 *
 *  manjae_on(rack, dan)        지금 만재면 1                         ← PO 틸트 확인 · 정지선 · 글자
 *  manjae_2s(rack, dan)        2초 그대로였던 만재면 1 (스침 X)      ← PO 정지선 · HMI 칸
 *  Manjae_Save(board, ports)   (CAN 인터럽트) 만재 보드 대답 1바이트 → di8[].raw (원본 그대로)
 *  Manjae_Set · Manjae_Load    쓰는 포트 · 극성 정하기 (CLI DI8 SET) · 켤 때 읽기
 *  manjae_change()             (Event_Task) 0.1초마다 보드에 묻기 + 바뀌면 CommQueue 에 'F'
 *  Manjae_Timer_2s()           (manjae_change 가 부름) 칸마다 따로 2초 → 확정 값 · 렉 알림 · 로그 · 부저
 *  Manjae_check_text(b, size)  프로토콜 글자 F_1_0001&F_2_0000       ← C 대답 · FF
 *  Manjae_event_text()         (Comm_Task) 'F' 받으면 PC 로 FF (cmd.c CMD_Event 가 부름)
 *  manjae_notice_off(rack)     만재 알림 · 칸 기억 끔 (0 = 네 렉 다)   ← 시작 버튼 · PC D_렉
 *  manjae_stop · manjae_clear  규칙 1 : 만재면 그 로더만 멈춤 걸기 · 풀기 (12/24, event.c 에서 옮김)
 *
 *  만재 보드 = 3DS_DI8 두 장 (CAN3 250k, 12/23. 전엔 메인 보드 핀 PE7 ~ 14), 스위치 1 · 2 = CAN ID 1 · 2
 *   어느 포트가 어느 렉인지 = 아래 Manjae_Order 한 곳 [현장] (현장 선이 다르면 그 줄의 렉 번호만 바꿈)
 *   물음 : 그 ID 로 'C' 0x00 0x05 (3바이트, 뒤 둘 = 떨림 거르기 5ms) → 대답 : 같은 ID 로 1바이트 (비트 0 ~ 7 = 포트 1 ~ 8). 안 물으면 안 보냄
 *   대답 비트 : 센서 꽂음 = 1 / 손 닿음 = 0 / 안 꽂음 = 0 (12/23 보드 1 포트 1 로 확인)
 *    → 손 닿음과 안 꽂음이 같은 0 이라 그 포트만 봐서는 모름 : 1 이 1초 넘게 온 포트 = 꽂힘 (plugged) 으로 기억 → 그 뒤 0 이면 만재 1
 *    → 센서를 뽑아도 0 = 만재로 보임 : CLI "DI8 CLEAR" 또는 재부팅으로 잊음
 *   설치가 끝나면 CLI "DI8 SET 1 0F 0" (보드 · 쓰는 포트 16진수 · 감지 값) 으로 FRAM 에 남김 → 켤 때 이미 만재인 칸도 앎
 *   손 닿음이 1 인 센서면 "DI8 SET 2 FF 1"
 *
 *  Created on: Oct 1, 2026
 *      Author: HWNOT
 */
#include "main.h"
#include "manjae.h"
#include "fdcan.h"          /* hfdcan3 · Send_to_Reader (CAN3 만재 보드) */
#include "net.h"
#include "cli.h"            /* CLI_Manjae : 바뀌면 CLI 창에 한 줄 */
#include "buzzer.h"
#include "status.h"         /* state (원점 중엔 FRAM 안 적음) · dual_roder[].pause (규칙 1) */
#include "run.h"            /* MOVE · CMD_MI (규칙 1 풀기 : 제 몫 MI) */
#include "debug.h"
#include "flag.h"
#include "cmsis_os.h"
#include "queue.h"          /* xQueuePeek : 큐 첫 칸 보기만 (run.c 와 같음) */
#include "comm.h"           /* MANJAE_MS · MANJAE_MISS 묻기 / SENSOR_MS : 만재 확정 2초 */
#include "save.h"           /* FD_ADDR (만재 포트 설정 자리) */
#include "fram.h"
#include <stdio.h>

#define FD_CHECK  0x0425    /* FRAM 만재 설정 표시 (fram.c POS_CHECK 와 같은 숫자) : 이게 있어야 값을 믿음 */

/* FRAM 에 적는 모양 (8바이트) */
typedef struct {
    uint16_t check;         /* FD_CHECK */
    uint8_t  use[3];        /* [1] · [2] 보드 */
    uint8_t  detect[3];
} DI8_SAVE;

/* ── 만재 변수 (전부 여기) ── */
int manjae_1;                               /* 만재 알림 중 (2초 넘게 만재) : 비트 0 = 렉1 · 비트 1 = 렉3 (0 = 없음). HMI RUN 이 지움 */
int manjae_2;                               /*                                  비트 0 = 렉2 · 비트 1 = 렉4 */
volatile DI8_BOARD di8[3];                  /* 보드 두 장 : 원본 · 설정 · 횟수 ([0] 안 씀). 처음 = 정한 포트 없음 · 감지 0 (CLI DI8 SET 으로 바꾸면 FRAM 값이 이김) */
static volatile uint8_t full_now[3];        /* 지금 8칸 ([1] 보드 1 · [2] 보드 2, 비트 1 = 만재) : manjae_change 가 원본을 바꿔 적음 */
static uint8_t full_2s[3];                  /* 2초 그대로였던 8칸 (처음 = 전부 빈칸) */
static uint8_t manjae_keep[5][5];           /* [렉][단] 1 = 2초 넘게 만재였던 칸 기억 : 손을 떼도 그 칸에 온 로더는 안 쏟고 앞에서 멈춤 (12/24 사용자). 지우기 = manjae_notice_off */


/* ── 포트 ↔ 렉 (Manjae_Order 가 적음) ── */
static uint8_t rack_board[5];               /* [렉] 보드 번호 (0 = 선 없음) */
static uint8_t rack_port[5];                /* [렉] 1단이 꽂힌 포트 (1 또는 5) */

/* 한 줄 = 보드 board 의 포트 port ~ port + 3 이 rack 렉의 1 ~ 4단 */
static void manjae_port(int board, int port, int rack)
{
    rack_board[rack] = board;
    rack_port[rack] = port;
}

/* [현장] 만재 선 순서 : 현장 선이 다르면 맨 뒤 렉 번호만 서로 바꿈 (켤 때 한 번, app_freertos.c Start_Event_Task)
   예) 보드 1 = 렉1 · 3, 보드 2 = 렉2 · 4 로 꽂혀 있으면 → 렉 번호를 위에서부터 1 · 3 · 2 · 4 로 */
void Manjae_Order(void)
{
    manjae_port(1, 1, 1);                   /* 보드 1 · 포트 1 ~ 4 = 렉 1 */
    manjae_port(1, 5, 2);                   /* 보드 1 · 포트 5 ~ 8 = 렉 2 */
    manjae_port(2, 1, 3);                   /* 보드 2 · 포트 1 ~ 4 = 렉 3 */
    manjae_port(2, 5, 4);                   /* 보드 2 · 포트 5 ~ 8 = 렉 4 */
}

/* 포트 → 렉 (CLI DI8). 없으면 0 */
int manjae_port_rack(int board, int port)
{
    for (int rack = 1; rack <= 4; rack++)
        if (rack_board[rack] == board && port >= rack_port[rack] && port < rack_port[rack] + 4) return rack;
    return 0;
}

/* 렉 → 보드 번호. 없는 렉 = 0 */
static int manjae_board(int rack)
{
    if (rack < 1 || rack > 4) return 0;
    return rack_board[rack];
}

/* 칸 → 그 보드 바이트 안의 비트. 없는 칸 = 0 */
static uint8_t manjae_bit(int rack, int dan)
{
    if (manjae_board(rack) == 0 || dan < 1 || dan > 4) return 0;
    return 1 << (rack_port[rack] + dan - 2);            /* 포트 1 = 비트 0 */
}

/* 지금 만재 : 1 = 만재 (없는 칸 = 빈칸) */
int manjae_on(int rack, int dan)
{
    return (full_now[manjae_board(rack)] & manjae_bit(rack, dan)) > 0;
}

/* 2초 확정 만재 : Manjae_Timer_2s 가 찍은 값으로 (스침은 안 보임) */
int manjae_2s(int rack, int dan)
{
    return (full_2s[manjae_board(rack)] & manjae_bit(rack, dan)) > 0;
}

/* CLI 글자 : 그 보드가 대답 안 하면 '?' (마지막 값을 믿지 않게) / 만재 '1' / 빈칸 '0' */
char manjae_char(int rack, int dan)
{
    int board = manjae_board(rack);

    if (di8[board].rx == 0 || di8[board].miss >= MANJAE_MISS) return '?';
    if (manjae_on(rack, dan)) return '1';
    return '0';
}

/* 쓰는 포트 · 극성 정하기 (CLI DI8 SET, Comm_Task) → 바로 적용 + FRAM 에 두 보드 다 적음. 성공 1 / 실패 0
   원점 중 'H' 에는 안 함 : Motor_Task 가 FRAM 을 읽는 중이라 SPI 가 겹침 */
int Manjae_Set(int board, uint8_t use, uint8_t detect)
{
    DI8_SAVE s = { FD_CHECK };

    if (board < 1 || board > 2 || detect > 1 || state.now == 'H') return 0;
    di8[board].use = use;
    di8[board].detect = detect;
    for (int n = 1; n <= 2; n++) {
        s.use[n] = di8[n].use;
        s.detect[n] = di8[n].detect;
    }
    return FRAM_Write(FD_ADDR, &s, sizeof(s));
}

/* (켤 때, Comm_Task) FRAM 에 정해 둔 것 읽기. 적힌 적 없으면 기본값 그대로 (꽂힌 포트를 스스로 찾음 · 감지 0) */
void Manjae_Load(void)
{
    DI8_SAVE s;

    if (FRAM_Read(FD_ADDR, &s, sizeof(s)) == 0) return;
    if (s.check == FD_CHECK) {
        for (int n = 1; n <= 2; n++) {
            di8[n].use = s.use[n];
            di8[n].detect = s.detect[n];
        }
    }
}

/* (CAN3 인터럽트, fdcan.c) 만재 보드 대답 : board 1 · 2, ports = 비트 0 ~ 7 = 포트 1 ~ 8. 원본 그대로 적기만
   끊겼다가 온 첫 대답은 버림 : 만재 보드가 막 켜지면 센서를 읽기 전이라 0 을 보냄 (다음 대답은 0.1초 뒤) */
void Manjae_Save(int board, uint8_t ports)
{
    int lost = (di8[board].miss >= MANJAE_MISS);        /* 1 = 끊겨 있었음 */

    di8[board].miss = 0;                                /* 대답함 = 살아 있음 */
    if (lost) return;
    di8[board].raw = ports;
    di8[board].rx_at = osKernelGetTickCount();
    di8[board].rx++;
}

/* 보드 하나에 묻기. MANJAE_MISS 번 연달아 대답 없음 (안 꽂음 · 빠짐 · 꺼짐) → 끊김 : 마지막 값 그대로 둠 + 로그 한 번 */
static void manjae_ask(int board)
{
    uint8_t cmd[3] = { 'C', 0x00, 0x05 };               /* 묻기 + 떨림 거르기 5ms (0x0005) */

    if (di8[board].miss < MANJAE_MISS) {                /* 이미 끊김이면 안 셈 (계속 묻기만 → 꽂으면 바로 살아남) */
        di8[board].miss++;
        if (di8[board].miss == MANJAE_MISS) Log_Debug(LOG_MANJAE_NONE, board);
    }
    Send_to_Reader(&hfdcan3, board, cmd, sizeof(cmd));  /* CAN ID = 보드 번호. 대답은 Manjae_Save 로 (miss 0) */
}

/* (Event_Task) 0.1초마다 두 보드에 묻기 → 16칸 중 하나라도 바뀌면 : PC 로 FF 바로 + 로그 (켤 때 첫 번째는 바뀜 → FF 한 번). 2초는 칸마다 따로 */
void manjae_change(void)
{
    static uint32_t asked_at;                           /* 지난번 물은 시각 */
    static uint32_t hold_at;                            /* 꽂힘 확인을 시작한 시각 */
    static uint8_t hold[3];                             /* 그때부터 계속 1 인 포트 */
    static int last = -1;                               /* 지난번 16칸 (처음엔 없는 값) */
    int one_sec = (osKernelGetTickCount() - hold_at >= 1000);   /* 1 = 확인 시작한 지 1초 */
    int now;                                            /* 지금 16칸 : 아래 8비트 = 보드 1, 위 8비트 = 보드 2 */
    uint8_t task_copy = PC_FF;                          /* 주문서 : 만재 바뀜 */

    if (osKernelGetTickCount() - asked_at >= MANJAE_MS) {
        asked_at = osKernelGetTickCount();
        manjae_ask(1);
        manjae_ask(2);
    }

    for (int board = 1; board <= 2; board++) {          /* 원본 → 만재 (안 꽂음 0 · 꽂음 0 · 손 닿음 1) */
        uint8_t raw = di8[board].raw;

        if (di8[board].rx == 0 || di8[board].miss >= MANJAE_MISS) { hold[board] = 0; continue; }   /* 모름 : 마지막 값 그대로 */

        if (di8[board].detect == 1) {                   /* 손 닿음 = 1 인 센서 : 정한 포트 그대로 */
            full_now[board] = raw & di8[board].use;
            continue;
        }
        hold[board] &= raw;                             /* 손 닿음 = 0 인 센서 : 1초 내내 1 이었던 포트 = 꽂힘 */
        if (one_sec) {
            di8[board].plugged |= hold[board];
            hold[board] = 0xFF;
        }
        full_now[board] = (di8[board].use | di8[board].plugged) & ~raw;   /* 꽂힌 포트가 0 = 만재 */
    }
    if (one_sec) hold_at = osKernelGetTickCount();

    Manjae_Timer_2s();                                  /* 칸마다 따로 2초 세기 (바뀐 게 없어도 늘) */

    now = full_now[1] | (full_now[2] << 8);
    if (now == last) return;                            /* 그대로 */
    last = now;
    Log_Debug(LOG_MANJAE_CHANGE,                        /* 렉마다 1 ~ 4단 (하나씩 꽂으며 확인용) */
              manjae_on(1, 1), manjae_on(1, 2), manjae_on(1, 3), manjae_on(1, 4),
              manjae_on(2, 1), manjae_on(2, 2), manjae_on(2, 3), manjae_on(2, 4),
              manjae_on(3, 1), manjae_on(3, 2), manjae_on(3, 3), manjae_on(3, 4),
              manjae_on(4, 1), manjae_on(4, 2), manjae_on(4, 3), manjae_on(4, 4));
    osMessageQueuePut(CommQueueHandle, &task_copy, 0, 0);   /* PC FF → Comm_Task (기다림 0 : 꽉 차면 버림) */
}

/* (Event_Task, manjae_change 가 한 바퀴마다 부름) 2초를 칸마다 따로 셈 (12/24 사용자. 전엔 타이머 하나라 아무 칸이나 바뀌면 16칸이 다 처음부터)
   그 칸이 바뀜 → 그 칸 시계만 처음부터 / 2초 그대로 → 그 칸만 확정. 새로 만재 확정 → 그 렉 알림 (RUN 까지) · 로그 · 부저 */
void Manjae_Timer_2s(void)
{
    static uint8_t  was[5][5];                          /* [렉][단] 지난 바퀴 값 (1 = 만재) */
    static uint32_t changed_at[5][5];                   /* [렉][단] 그 칸이 마지막으로 바뀐 시각 ms */
    int found = 0;                                      /* 1 = 이번에 새로 확정된 만재가 있음 */

    for (int rack = 1; rack <= 4; rack++) {
        for (int dan = 1; dan <= 4; dan++) {
            int full = manjae_on(rack, dan);

            if (was[rack][dan] == full) {               /* 그대로 */
                if (osKernelGetTickCount() - changed_at[rack][dan] < SENSOR_MS) continue;   /* 아직 2초 안 됨 */
                if (full == 0) full_2s[manjae_board(rack)] &= ~manjae_bit(rack, dan);       /* 빈칸 확정 */
                if (full && manjae_2s(rack, dan) == 0) {                                    /* 만재 확정 (한 번만) */
                    full_2s[manjae_board(rack)] |= manjae_bit(rack, dan);
                    manjae_keep[rack][dan] = 1;                                             /* 이 칸 기억 (시작 버튼 · PC D_렉 까지) */
                    if (rack == 1) manjae_1 |= 1;
                    if (rack == 3) manjae_1 |= 2;
                    if (rack == 2) manjae_2 |= 1;
                    if (rack == 4) manjae_2 |= 2;
                    found = 1;
                }
            }
            else {                                      /* 바뀜 → 이 칸만 처음부터 */
                was[rack][dan] = full;
                changed_at[rack][dan] = osKernelGetTickCount();
            }
        }
    }
    if (found) {
        Log_Debug(LOG_MANJAE_FULL);
        Buzzer_On();                                    /* PC 연결 중이면 안 켜짐 (buzzer.c) */
    }
}

/* 프로토콜 글자 : F_1_0001&F_2_0000&F_3_0000&F_4_0000 (렉마다 1 ~ 4단, 1 = 만재) — C 대답 · FF 가 같이 씀
   렉 수 (FS 의 렉 개수) 만큼 이어 붙임 : 4개 = 35글자 (12/23, 전엔 렉 1 · 2 만) */
void Manjae_check_text(char *b, int size)
{
    const char *sep = "";                               /* 렉 사이 글자 : 첫 렉은 없음, 다음부터 & */
    int len = 0;                                        /* 지금까지 쓴 글자 수 */

    b[0] = 0;
    for (int rack = 1; rack <= 4 && rack <= save.fs.rack_channel && len < size; rack++) {
        len += snprintf(b + len, size - len, "%sF_%d_%d%d%d%d", sep, rack,
                        manjae_on(rack, 1), manjae_on(rack, 2), manjae_on(rack, 3), manjae_on(rack, 4));
        sep = "&";
    }
}

/* (Comm_Task) 'F' 받으면 PC 로 FF_1_0001&F_2_0000 (cmd.c CMD_Event 가 부름) */
void Manjae_event_text(void)
{
    char b[48] = "F";                                  /* FF = F + F_1_… */

    Manjae_check_text(b + 1, sizeof(b) - 1);
    send_event(b);
    CLI_Manjae();                                       /* 바뀔 때마다 CLI 창에도 한 줄 (손 대며 확인용, 12/23) */
}

/* 만재 알림 끔 (시작 버튼 = 0 네 렉 다 / PC D_렉 = 그 렉만) : 화면 · 램프 알림 + 지금 비어 있는 칸의 기억. 아직 막힌 칸은 계속 기억 */
void manjae_notice_off(int rack)
{
    if (rack == 0 || rack == 1) manjae_1 &= ~1;
    if (rack == 0 || rack == 2) manjae_2 &= ~1;
    if (rack == 0 || rack == 3) manjae_1 &= ~2;
    if (rack == 0 || rack == 4) manjae_2 &= ~2;

    for (int r = 1; r <= 4; r++) {
        for (int dan = 1; dan <= 4; dan++) {
            if ((rack == 0 || rack == r) && manjae_on(r, dan) == 0) manjae_keep[r][dan] = 0;   /* 치웠음 = 기억 지움 */
        }
    }
}


/* ======================= 규칙 1 (12/24 사용자) : 만재면 그 로더만 멈춤 ======================= */

/* 멈춤 걸기 (Motor 태스크, run.c PO 가 부름). 1 = 걸음 / 0 = 만재 아님 (바로 지나감)
   ① 쏟기 전 (가기 전부터 만재 · 2초 넘게 만재였던 칸이면 안 쏟음) ② 쏟고 틸트 복귀 · Y 목표값으로 돌아온 뒤
   막혀 있으면 2초 확정까지 봄 : 그 사이 비면 스침 = 0. 걸기만 함 → 서서 기다리는 곳 = run.c manjae_wait */
int manjae_stop(int channel, int rack, int dan)
{
    uint8_t task_copy = PC_PAUSE;                       /* 주문서 : PC 로 FF + PPAUSE: F */
    uint32_t start = osKernelGetTickCount();            /* 보기 시작한 시각 */

    while (manjae_on(rack, dan) && manjae_2s(rack, dan) == 0 && Motor_Stop() == 0
           && osKernelGetTickCount() - start < 2 * SENSOR_MS) osDelay(20);   /* 2초 확정 기다림 (제한 4초) */
    if (Motor_Stop()) return 0;
    if (manjae_on(rack, dan) == 0 && manjae_keep[rack][dan] == 0) return 0;   /* 지금도 비었고 기억도 없음 = 만재 아님 */

    dual_roder[channel].pause = 'F';                    /* 이 로더만 */
    osMessageQueuePut(CommQueueHandle, &task_copy, 0, 0);   /* → Comm_Task (status.c Status_PC) */
    Buzzer_On();
    Log_Debug(LOG_PAUSE_SET, 'F', rack);                /* PAUSE F rack 3 */
    return 1;
}

/* 풀기 (시작 버튼 event.c btn_run · PC D_렉 cmd.c) : 멈춘 자리에서 하던 일 이어서 = 남은 PO → 제 몫 MI (입고로)
   안 멈춘 로더 · 기계가 멈춤 · 수동 · 알람이면 아무것도 안 함
   제 몫 MI : 서 있는 동안 PC 의 MI 는 상대 로더가 대신 받고 AI 도 보냄 → 도로 안 주면 MI 없이 렉에 남아 상대 길을 막음 (시험 10번 다 막힘 → 0)
              렉 번호 0 = AI 는 또 안 보냄 (cmd.c CMD_Done). 속도는 지금 PO 것 그대로
   순서 : 주문서 보기 → 멈춤 끝 → MI 넣기 (먼저 넣으면 run.c manjae_wait 가 상대에게 넘김) */
void manjae_clear(int channel)
{
    MOVE mi = { CMD_MI };                               /* 제 몫 MI */
    osMessageQueueId_t q = MoveQueueHandle;             /* 그 로더 주문 큐 (A) */

    if (channel == 2) q = MoveQueueBHandle;             /* B */
    if (dual_roder[channel].pause && (state.now == 'W' || state.now == 'R')) {
        xQueuePeek((QueueHandle_t)q, &mi, 0);           /* 지금 PO 주문서 베끼기 (큐에는 그대로) */
        mi.cmd = CMD_MI;
        mi.rack = 0;
        dual_roder[channel].pause = 0;                  /* 멈춤 끝 */
        osMessageQueuePut(q, &mi, 0, 0);                /* 둘째 칸 (받아 둔 MI 가 아직 있으면 꽉 차서 안 들어감 = 그걸 함) */
        Log_Debug(LOG_CLEAR);
    }
}
