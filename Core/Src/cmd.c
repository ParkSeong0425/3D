/*
 * cmd.c : PC 명령 확인 → 틀리면 NAK / 맞으면 ACK + 그 파일 함수 실행 (움직임은 run.c 모터 문 Motor_Request)
 *         프로토콜 글자는 그 파일에 : 만재 manjae.c · 카드 rfid.c · 상태 status.c · 램프 lamp.c · 부저 buzzer.c (MI/MO/PO 숫자 확인은 여기 CMD_Run)
 *         PC 로 먼저 알림 (FF · UT/UU · PPAUSE · S_1_A_..) 은 그 파일이 CommQueue 에 주문서 → CMD_Event 가 그 파일 함수 부름
 *
 *  글자 모양 : STX + 번호 2글자 + (ACK / NAK) + 내용 + ETX  (번호는 net.c 가 CMD_Run(no, s) 로 따로 줌 → 대답에 그대로)
 *
 *  ── 함수 ──
 *   cmd_answer        : 명령 대답 (그 명령 번호 + ACK 받았다 / NAK 못 받았다)
 *   CMD_Event         : (Comm_Task) CommQueue 주문서 F · U · P · A → Manjae_event_text · Rfid_event_text · Status_PC · Alarm_PC
 *   Done_Send         : (Motor_Task) 동작 끝 → 완료응답 AI · AO · EO 칸에 넣기
 *   CMD_Done          : (Comm_Task) 완료응답 보내기 — ANS_1 승인까지 1초마다 · 승인 때 W / ANS_0 한 번 · 바로 W
 *   CMD_Run           : (Comm_Task) PC 승인 · 대답 (맨 앞) / 명령 확인
 *                       FS · FP · FI · FD (설정 저장) / MI · MO · PO · I (움직임 → 초인종) / C (상태) / S (일시정지)
 *                       D (억지로 풀기) / LL (램프) / R (카드) / B (부저) / ALL_거래처 (FS + FP 기본 설정 저장) / ANS (완료응답 방식)
 *
 *  Created on: Sep 15, 2026
 *      Author: HWNOT
 */
#include "cmd.h"
#include "save.h"
#include "net.h"
#include "run.h"
#include "status.h"
#include "manjae.h"
#include "event.h"
#include "alarm.h"
#include "rfid.h"
#include "lamp.h"
#include "buzzer.h"
#include "debug.h"
#include "flag.h"
#include "main.h"
#include "cmsis_os2.h"
#include "comm.h"           /* MOVE_DONE_MS : 완료응답 다시 보내기 */

#include <stdio.h>
#include <string.h>

#define CMD_FS  (('F' << 8) | 'S')
#define CMD_FP  (('F' << 8) | 'P')
#define CMD_FI  (('F' << 8) | 'I')
#define CMD_C   ('C' << 8)
#define CMD_FD  (('F' << 8) | 'D')
#define CMD_RFID ('R' << 8)
#define CMD_LAMP (('L' << 8) | 'L')
#define CMD_D   (('D' << 8) | '_')    /* D_1 ~ D_4 : 그 렉 만재 해제 (12/23) */
#define CMD_BUZZER (('B' << 8) | '_')   /* 01B_1_1@B_2_1 : 채널 1~8 켬(1) / 끔(0) */
#define CMD_ALL (('A' << 8) | 'L')      /* ALL_거래처 : 그 거래처 기본 설정(FS + FP) 한 번에 저장 */
#define CMD_ANS (('A' << 8) | 'N')      /* ANS_1 / ANS_0 : 완료응답 방식 */
#define CMD_X   ('x' << 8)              /* x : X 엔코더 리셋 (12/25) */

static volatile int done_wait = 1;      /* 1 = ANS_1 (기본) : PC 승인까지 1초마다 · 승인 때 W / 0 = ANS_0 : 한 번만 · 바로 W */
#define DONE_COUNT  4                   /* 완료응답 줄 칸 수 = 로더 2대 × 큐 2칸 (12/09 : 2칸이면 세 번째가 두 번째를 덮어 하나 사라짐) */
static char done_text[DONE_COUNT][24];  /* 완료응답 줄 AI_1_1_2 · AO_… · EO_… : [0] 지금 보내는 것 · [1] ~ [3] 다음 차례 */


/* 명령 대답 : STX + 번호(그 명령 번호 그대로) + A_N + 글자 + ETX
   A_N : ACK 받았다 (08<ACK>MI_1_1_2) / NAK 못 받았다 (08<NAK>bad_data). 완료응답 · 이벤트는 net.c send_event */
static void cmd_answer(int no, char A_N, char *text)
{
    char tx[170];
    int len = snprintf(tx, sizeof(tx), "%c%02d%c%s%c", STX, no, A_N, text, ETX);

    send_socket((uint8_t *)tx, len);
}

/* 완료 끝 : AI · EO 면 대기 W (AO 는 R 그대로 : 프로토콜 · 사수) + 앞 칸 비우고 다음 것을 앞으로
   승인 기다리는 동안 일시정지를 눌렀으면 (S) 풀 때 대기로 가게 */
static void done_end(void)
{
    int i;

    if (done_text[0][0] == 0) return;                               /* 할 것 없음 */
    if (done_text[0][0] == 'E' || done_text[0][1] == 'I') {         /* EO · AI */
        if (state.now == 'R') state.now = 'W';
        if (state.now == 'S' && state.prev == 'R') state.prev = 'W';
    }
    osKernelLock();                                                 /* 줄 당기기 = 한 번에 (Motor 태스크 Done_Send 가 끼어들지 않게) */
    for (i = 0; i < DONE_COUNT - 1; i++) {                          /* 한 칸씩 앞으로 (없으면 빈 칸이 옴) */
        memcpy(done_text[i], done_text[i + 1], sizeof(done_text[0]));
    }
    done_text[DONE_COUNT - 1][0] = 0;                               /* 맨 끝 칸 비움 */
    osKernelUnlock();
}

/* (Motor_Task · Motor_B_Task, run.c move_done) 동작 끝 → 완료응답 줄 앞에서부터 첫 빈 칸에 넣기 → CMD_Done 이 앞 칸부터 보냄
   다 차 있으면 (PC 가 오래 승인 안 함) 버리고 로그 */
void Done_Send(char *text)
{
    int i;

    osKernelLock();                                                 /* 두 로더 태스크가 같이 넣어도 한 칸씩 */
    for (i = 0; i < DONE_COUNT; i++) {
        if (done_text[i][0] == 0) {
            snprintf(done_text[i], sizeof(done_text[0]), "%s", text);
            break;
        }
    }
    osKernelUnlock();
    if (i == DONE_COUNT) Log_Debug(LOG_DONE_FULL, text);            /* 다 참 → 이 완료응답 버림 */
}

/* (Comm_Task 한 바퀴) PC 알림 주문 기다림 (오면 바로, 없어도 1ms) → 그 파일 함수가 PC 로 보냄 ('N' 은 깨우기만 : NET_Run 이 읽음)
   만재 · 카드를 끄면 (스위치판 manjae_change · Rfid_Init 주석) 'F' · 'U' 가 안 와서 저절로 안 보냄 */
void CMD_Event(void)
{
    uint8_t task_copy = 0;                              /* 꺼낸 주문서 (없으면 0) */

    osMessageQueueGet(CommQueueHandle, &task_copy, NULL, 1);
    if (task_copy == PC_FF)    Manjae_event_text();     /* 만재 → FF (manjae.c) */
    if (task_copy == PC_CARD)  Rfid_event_text();       /* 카드 → UT · UU (rfid.c) */
    if (task_copy == PC_PAUSE) Status_PC();             /* 일시정지 → (FF +) PPAUSE (status.c) */
    if (task_copy == PC_ALARM) Alarm_PC();              /* 알람 → S_1_A_09 (alarm.c) */
}

/* (Comm_Task 반복문) 완료응답 보내기 : 1초마다 (처음은 바로)
   ANS_1 = PC 승인 올 때까지 다시 (승인은 CMD_Run 맨 앞) / ANS_0 = 한 번 보내고 끝 / PC 연결 없음 = 기다리지 않고 끝 */
void CMD_Done(void)
{
    static uint32_t sent_at;                                        /* 마지막으로 보낸 시각 */

    if (done_text[0][0] == 0) { sent_at = 0; return; }              /* 할 것 없음 (다음 것은 바로 보내게 시계도 처음으로) */
    if (PC_On() == 0) { done_end(); return; }                       /* PC 없음 : 기다리지 않음 */
    if (done_text[0][3] == '0') { done_end(); return; }             /* 렉 0 = 만재 풀린 로더의 제 몫 MI : AI 는 상대가 이미 보냄 → 안 보내고 끝 (manjae.c manjae_clear, 12/24) */
    if (osKernelGetTickCount() - sent_at < MOVE_DONE_MS) return;     /* 1초 안 됨 (comm.h) */
    sent_at = osKernelGetTickCount();
    send_event(done_text[0]);                                       /* 23AI_1_1_2 (앞 칸) */
    if (done_wait == 0) { done_end(); sent_at = 0; }                /* ANS_0 : 한 번으로 끝 → 다음 칸은 바로 */
}



/* 명령 받기 (Comm_Task) : 명령이 맞나 확인 → 아니면 NAK / 맞으면 ACK + 그 파일 함수 실행. 움직이는 명령은 Motor_Task 에 넘기고 바로 돌아감
   PC_num = 그 명령 번호 (PC 가 붙인 번호 그대로 — net.c send_cmd), s = 번호 뺀 내용만 (STX · ETX · 번호 없음)  예) CMD_Run(8, "MI_1_1_2") */
void CMD_Run(int PC_num, char *s)
{
    int cmd;

    int rack;
    char type;
    int rack_channel;

    int in_x, in_y;
    int left_x, left_y;
    int right_x, right_y;
    int option;               /* FS 옵션 5자리 (10000 ~ 00001, 마지막 = 틸팅 검사) */
    int fi_no;                /* FI 의 항목 번호 */
    char fp_no;              /* FP 의 항목 글자 ('1' ~ '9', ':' 10 ';' 11 '<' 12 '=' 13) */
    int value[9];
    MOVE m;                   /* 모터 주문 (MI · MO · PO · I) → run.c Motor_Request */
    char a_hi, b_hi;          /* NAK 로그 : A · B 글자 앞 칸 ('M' · 'P', 한 글자 상태면 빈칸) */
    int n;                    /* 읽은 숫자 개수 */
    int need;                 /* FP : 그 항목에 와야 하는 숫자 개수 */
    char st[80];              /* C 대답 : 렉 상태 (status.c) */
    char mj[40];              /* C 대답 : 만재 렉 4개 (manjae.c) */
    char text[130];           /* C · R 대답 글자 (카드 렉 4개 = 79글자) */

    /* PC 대답 : 23<ACK>AI_1_1_2 (완료응답 승인) / 23<ACK>FF… · UT… (이벤트 대답 → 받기만) */
    if (s[0] == ACK) {
        if (strcmp(s + 1, done_text[0]) == 0) done_end();           /* 승인 → 완료 끝 (다음 칸이 있으면 CMD_Done 이 이어서) */
        return;
    }
    if (strcmp(s, done_text[0]) == 0) { done_end(); return; }       /* 승인 (ACK 없이 23AI_1_1_2) */

    cmd = (s[0] << 8) | s[1];

    switch (cmd)

    {
    /* FS : 장비 / 위치 개수 */
    case CMD_FS:
        if (sscanf(s, "FS_%d_%c%1d%1d%1d%1d%1d%1d%1d%5d",
                   &rack, &type, &rack_channel,
                   &in_x, &in_y, &left_x, &left_y,
                   &right_x, &right_y, &option) == 10 &&
            FS(rack, type, rack_channel,
               in_x, in_y, left_x, left_y,
               right_x, right_y, option))
            cmd_answer(PC_num, ACK, s);
        else
            cmd_answer(PC_num, NAK, "bad_data");
        break;

    /* FP : 설정번호 확인 → 데이터 개수 확인 → 저장 */
    case CMD_FP:
        if (sscanf(s, "FP_%d_%c", &rack, &fp_no) != 2) {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        need = 0;                                   /* 항목마다 숫자 개수가 다름 (0 = 모르는 항목) */
        switch (fp_no) {
        case '1': case '8': case '9': case ':':
            need = 1;
            break;

        case '2': need = save.fs.in_y;    break;
        case '3': need = save.fs.left_x;  break;
        case '4': need = save.fs.left_y;  break;
        case '5': need = save.fs.right_x; break;
        case '6': need = save.fs.right_y; break;

        case '7': need = 5; break;

        case ';': case '<':
            need = 3;
            break;

        case '=':                                   /* 방어벽 X · Y (듀얼 11/27) */
            need = 2;
            break;
        }

        if (rack != 1 || need < 1 ||
            sscanf(s, "FP_%d_%c_%d_%d_%d_%d_%d_%d_%d_%d_%d",
                   &rack, &fp_no,
                   &value[0], &value[1], &value[2],
                   &value[3], &value[4], &value[5],
                   &value[6], &value[7], &value[8]) != need + 2)
        {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        if (FP(rack, fp_no, value))
            cmd_answer(PC_num, ACK, s);
        else
            cmd_answer(PC_num, NAK, "bad_data");
        break;

    /* FI */
    case CMD_FI:

        /* FI 1~4 : IP 형식 */
        if (sscanf(s,
                "FI_1_%d_%d.%d.%d.%d",
                &fi_no,
                &value[0],
                &value[1],
                &value[2],
                &value[3]) == 5)
        {
            if (FI(fi_no, value))
                cmd_answer(PC_num, ACK, s);
            else
                cmd_answer(PC_num, NAK, "bad_data");

            break;
        }

        /* FI 5~7 : 숫자 하나 */
        if (sscanf(s,
                "FI_1_%d_%d",
                &fi_no,
                &value[0]) == 2)
        {
            if (FI(fi_no, value))
                cmd_answer(PC_num, ACK, s);
            else
                cmd_answer(PC_num, NAK, "bad_data");

            break;
        }

        cmd_answer(PC_num, NAK, "bad_data");
        break;


    /* FD */
    case CMD_FD:

        if (strcmp(s, "FD_1") != 0)
        {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        if (FD())
            cmd_answer(PC_num, ACK, s);
        else
            cmd_answer(PC_num, NAK, "fram_error");

        break;

    /* X 엔코더 리셋 : 01x → 두 X 바퀴 수 0 (save.c X_Reset). 되면 원점을 다시 잡아야 움직임 (시작 버튼 · PC I) */
    case CMD_X:

        if (strcmp(s, "x") == 0 && X_Reset())
            cmd_answer(PC_num, ACK, s);
        else
            cmd_answer(PC_num, NAK, "can not change x encoder");    /* 운전 중 · 드라이브가 대답 없음 */

        break;


    /* 입고 · 출고 · 분배 : MO_1_2_3_080_080_500_050_045 (PO 는 끝에 _틸팅검사) → 확인 → 모터 문 run.c Motor_Request (실행은 MI · MO · PO) */
    case CMD_MI:
    case CMD_MO:
    case CMD_PO:

        /* 숫자 읽기 : 렉_열_단_리프트속도_틸트속도_동작대기_틸트복귀대기_틸팅각도 (+ PO 만 _틸팅검사) */
        m.cmd = cmd;
        m.tilt_check = 0;
        n = sscanf(s + 3, "%d_%d_%d_%d_%d_%d_%d_%d_%d",
                   &m.rack, &m.col, &m.dan, &m.lift_speed, &m.tilt_speed,
                   &m.delay, &m.return_delay, &m.tilt_angle, &m.tilt_check);

        /* 검사 : 개수 (MI · MO 8개, PO 9개) · 렉 · 열 · 단 · 속도 10~100 · 동작 대기 0 이상
                  PO 만 : 복귀 대기 20~300 (0.2 ~ 3초) · 각도 20~90 · 틸팅 검사 0 / 1 */
        if (n != (cmd == CMD_PO ? 9 : 8) ||
            m.rack < 1 || m.rack > save.fs.rack_channel ||
            (cmd == CMD_MI && (m.col != 1 || m.dan < 1 || m.dan > save.fs.in_y)) ||
            (cmd != CMD_MI && m.rack % 2 == 1 && (m.col < 1 || m.col > save.fs.right_x || m.dan < 1 || m.dan > save.fs.right_y)) ||
            (cmd != CMD_MI && m.rack % 2 == 0 && (m.col < 1 || m.col > save.fs.left_x  || m.dan < 1 || m.dan > save.fs.left_y))  ||
            m.lift_speed < 10 || m.lift_speed > 100 || m.tilt_speed < 10 || m.tilt_speed > 100 || m.delay < 0 ||
            (cmd == CMD_PO && (m.return_delay < 20 || m.return_delay > 300 ||
                               m.tilt_angle < 20 || m.tilt_angle > 90 || m.tilt_check < 0 || m.tilt_check > 1)))
        {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        /* 받을 로더 없음 · 상태가 W · R · S 아님 (수동 · 알람 · 초기상태 · 원점중) → 못 받음
           (12/09 : 앞 완료응답 승인 전이어도 받음 — 두 로더라 A 승인을 기다리면 B 명령까지 NAK, 규칙 4) */
        if (Motor_Request(m) == 0)
        {
            /* 튕긴 이유 찾기 로그 (12/09) : 명령 · A · B 글자 (MI · PO 는 두 글자, W · R · O · T 는 한 글자 + 빈칸) · 큐 개수 · 기계 상태 */
            a_hi = dual_roder[1].now_doing >> 8;
            b_hi = dual_roder[2].now_doing >> 8;
            if (a_hi == 0) a_hi = ' ';
            if (b_hi == 0) b_hi = ' ';
            Log_Debug(LOG_NAK, s, a_hi, dual_roder[1].now_doing & 0xFF, (unsigned long)osMessageQueueGetCount(MoveQueueHandle),
                      b_hi, dual_roder[2].now_doing & 0xFF, (unsigned long)osMessageQueueGetCount(MoveQueueBHandle), state.now);
            cmd_answer(PC_num, NAK, "can_not_command");
            break;
        }

        cmd_answer(PC_num, ACK, s);                                             /* 받았다 */
        Log_Debug(LOG_MOVE, s[0], s[1], m.rack, m.col, m.dan);                  /* 로그 : MI  rack 1  Block 2  floor 3  Move */
        break;

    /* 상태 조회 : 렉 수(rack_channel)만큼 S_1_W&S_2_A_03&S_3_W … + 만재 F_1_0001&F_2_0000 */
    case CMD_C:
        Log_Debug(LOG_CHECK_PC);
        Status_Text(st, sizeof(st));                /* 렉 상태 (status.c) */
        Manjae_check_text(mj, sizeof(mj));          /* 만재 (manjae.c) */
        snprintf(text, sizeof(text), "%s&%s", st, mj);
        cmd_answer(PC_num, ACK, text);
        break;

    /* 일시정지 : S_1 → 모든 렉 멈춤 표시 (이유 M 사용자). MI 도착 · PO 정지선에서 섬, HMI RUN 으로 풂
       [시험 11/27] 비상정지 버튼이 없어서 지금은 S_1 = 비상정지 : 6대 바로 멈춤 + 알람 09. 풀기 = PC I (알람 리셋 → 재부팅)
       시험 끝나면 아래 두 줄 지우고 Pause_Set 줄 주석 풀기 */
    case CMD_S:

        if (strcmp(s, "S_1") != 0 && strcmp(s, "S_2") != 0)    /* 프로토콜 01S_채널 (1 = A · 2 = B, 12/10). 지금은 둘 다 비상정지 */
        {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        //Pause_Set(0, 'M');        /* 일시정지 : 모든 렉, 이유 사용자 (+ 부저 · 로그) */
        A_09();                     /* [시험] 6대 바로 멈춤 (E_S) + 알람 09 + PC 로 S_1_A_09 + 부저 */
        state.now = 'A';            /* [시험] 버튼이 없어 'E' 를 못 풂 → 'A' 로 두어 PC I 로 풂 */
        Log_Debug(LOG_PAUSE_PC);    /* PC S 로 멈춤 */
        cmd_answer(PC_num, ACK, s);
        break;

    /* 만재 해제 : D_렉 (1 ~ 4) → 그 렉 만재 알림만 끝 (센서가 만재여도. HMI "만재" · 부저) + 만재(F) 로 멈춘 것 이어서. 틸트(T) · 사용자(M) 는 HMI 시작
       12/23 사용자 : 채널 1 · 2 → 렉 1 ~ 4. ※ FD_1 은 네트워크 공장값 (다른 명령) */
    case CMD_D:

        if (strlen(s) > 3 || s[2] < '1' || s[2] > '4')
        {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        osKernelLock();                         /* 타이머(만재 2초)가 같은 칸을 쓰는 중에 안 끼게 */
        manjae_notice_off(s[2] - '0');          /* 그 렉 알림 + 치운 칸 기억 끔 (manjae.c) */
        osKernelUnlock();
        if (manjae_1 == 0 && manjae_2 == 0 && Motor_Stop() == 0) Buzzer_Off();   /* 만재 렉이 더 없고 알람도 아니면 부저 끔 */
        for (n = 1; n <= 2; n++) {              /* 그 렉에서 만재로 혼자 멈춘 로더 풀기 (센서가 아직 만재여도 = 억지로). 수동 · 일시정지 중엔 안 풂 (12/24 규칙 1) */
            if (dual_roder[n].rack == s[2] - '0') manjae_clear(n);   /* 하던 일 이어서 (manjae.c) */
        }
        cmd_answer(PC_num, ACK, s);
        break;

    /* 초기화 : I → 늘 6대 멈춤 → ACK → 재부팅 (켜지면 모터 대답 기다림 → 드라이브 알람 리셋 → 원점). 운전 중 · 멈춘 MI · 실패한 PO 도 다 풀림 (12/04)
       알람 · 긴급정지 중에도 받음 (12/23 사용자). 단 버튼이 눌린 채면 재부팅 뒤에도 긴급정지 (estop_event 가 원점 주문보다 먼저 'E') → 안 움직임 : 버튼을 풀고 I 를 한 번 더 */
    case CMD_I:

        if (strcmp(s, "I") != 0)
        {
            cmd_answer(PC_num, NAK, "bad_data");
            break;
        }

        if (Motor_Stop() == 0) state.now = 'A';             /* 1. 모터 문 닫음 (Motor_Stop = 1) : 로더 태스크가 그 사이 새 이동을 못 보냄. 'E' · 'A' 면 이미 닫힘 */
        E_S();                                              /* 2. 6대 멈춤 (드라이브 알람 리셋은 켜진 뒤 motor_basic_init 맨 앞, 12/10) */
        Log_Debug(LOG_I_REBOOT);                           /*    로그 (재부팅 전에 못 나갈 수도 있음 → 켜진 뒤 HOME start 로 확인) */
        cmd_answer(PC_num, ACK, s);                         /* 3. 받았다 */
        osDelay(200);                                       /*    ACK 가 선으로 나갈 시간 */
        NVIC_SystemReset();                                 /* 4. 재부팅 : 2500 · 58080 · 50001 연결 끊김 → PC 다시 접속 */
        break;


     /* 램프 : 01LL_렉_램프_모드시간&L_렉_램프_모드시간… (램프 1 적 2 녹 3 황, 모드 0 끔 1 켬 2 깜빡, 시간 '0'~'l' = 0~60초, 0 = 계속) */
    case CMD_LAMP:
          cmd_answer(PC_num, ACK, s);     /* 받았다 먼저 (문서 · 사수 : LL 응답 = ACK) */
          Lamp_Cmd(s);                    /* 풀기 · 켜기 (lamp.c, 틀린 묶음에서 멈춤) */
          break;
    /* 카드 조회 : UT_1_A1B1C1D1A2B2C2&UU_2_00000000000000 (글자는 rfid.c) */
    case CMD_RFID:
        Log_Debug(LOG_RFID_PC);
        Rfid_check_text(text, sizeof(text));
        cmd_answer(PC_num, ACK, text);
        break;

    /* 부저 : 01B_채널_값@B_채널_값… (buzzer.c, 이 로더 채널만 부저에) */
    case CMD_BUZZER:
        cmd_answer(PC_num, ACK, s);     /* 받았다 먼저 (문서 · 사수 : B 응답 = ACK) */
        Buzzer_Cmd(s);                  /* 부저 (buzzer.c, 틀리면 아무것도 안 바꿈) */
        break;

    /* 거래처 기본 설정 : ALL_거래처 → FS + FP 를 그 거래처 값으로 한 번에 저장 (값은 save.c Setting_Default_거래처)
       거래처 추가 : 아래 if 줄을 복사해서 글자와 함수 이름만 바꿈 */
    case CMD_ALL:
        if (strcmp(s, "ALL_PIMZ") == 0 && Setting_Default_PIMZ()) { done_wait = 1; cmd_answer(PC_num, ACK, s); break; }   /* 거래처 PIMZ (+ 완료응답 기본 ANS_1) */

        cmd_answer(PC_num, NAK, "bad_data");                /* 모르는 거래처 · FRAM 저장 실패 */
        break;

    /* 완료응답 방식 : ANS_1 = PC 승인까지 1초마다 · 승인 때 W (기본, 켤 때 · ALL_PIMZ) / ANS_0 = 한 번만 · 도착 때 W (시험) */
    case CMD_ANS:
        if      (strcmp(s, "ANS_1") == 0) done_wait = 1;
        else if (strcmp(s, "ANS_0") == 0) done_wait = 0;
        else { cmd_answer(PC_num, NAK, "bad_data"); break; }
        cmd_answer(PC_num, ACK, s);
        break;

    default:
        cmd_answer(PC_num, NAK, "bad_command");
        break;
    }
}
