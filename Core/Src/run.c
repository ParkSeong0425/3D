/*
 * run.c : 로더 동작 — a_motor 의 기본 움직임 (x_move · y_move · x_home · y_home) 을 모아 원점 · MI · MO · PO 를 만듦
 *   주문     Motor_Request (아무 태스크 : 로더 큐에 넣기) → Motor_Run (로더 태스크 : 주문서 하나 실행 → move_done 완료응답 · 로그)
 *   동작     motor_basic_init · I · MI · MO · PO · E_S   (MI · MO · PO 는 좌표 · 높이 숫자를 받음, 표 찾기는 Motor_Run 한 곳)
 *   원점     I = FRAM 으로 겹침이면 safe_x 만큼 떼기 → Y 원점 (먼저 닿은 대 W 500 · 나중 대 20) → X 원점 (y_home · x_home · home_end 를 I 안에서 바로, 11/30)
 *   PO       MO → (이미 만재면 이 로더만 멈춤) → 'T' → 쏟기 → 가운데 → Y 단으로 → (만재면 이 로더만 멈춤) → 'O'   (12/07, 만재 12/24 규칙 1)
 *   FRAM     REG_FRAM (Comm_Task, 칠판 한 바퀴마다 X · Y 위치 저장)
 *
 *  듀얼 (11/23 ~) : 모터 6대 AIM, 주소 1 A-Y · 2 A-틸트 · 3 A-X · 4 B-Y · 5 B-틸트 · 6 B-X (로더 channel : Y = channel×3−2 · X = channel×3)
 *   x_move · y_move · AM_Arrive 는 (주소, 펄스) → mm 는 X_MM · Y_MM 로 바꿔 넘김 (a_motor.h, 1mm = 10펄스 · Y 위 = + · X x2 쪽 = +)
 *  12/09 사용자 구조 : MI · MO · PO = threeD 모양 (줄마다 한 동작) / 길 판단은 MO 안 반복 (12/17 : 옛 moving · find_way → Check_best_way_of_MI · Make_4_way · Move_by_way) (방어벽 = Check_Safe_Wall)
 *   두 로더는 따로 동시에. 20 로더는 길이 비면 스스로 W 500 (Motor_Run, 규칙 ③)
 *   ⚠ 막는 기울기 방향 (A 2 · 4렉 · B 1 · 3렉, 12/17) 은 틸트 시험으로 확인 → [방향] 줄 (tilts_to · PO) 두 곳
 */
#include "run.h"
#include "a_motor.h"
#include "t_motor.h"        /* 틸트 TL57 (TM_Init · TM_Stop, 12/02) */
#include "debug.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"          /* xQueuePeek (주문 보기만) */
#include "status.h"
#include "cmd.h"
#include "alarm.h"
#include "manjae.h"
#include "event.h"          /* manjae_stop (규칙 1 : 만재면 그 로더만 멈춤, 12/24) */
#include "save.h"
#include "fram.h"           /* yFRAM · xFRAM (REG_FRAM) · FRAM_YRead · FRAM_XRead (I) */
#include "flag.h"           /* BOARD_NEW : 입고 나갈 때 X 가 490 지나는지 칠판 초인종으로 봄 (12/12) */
#include <stdio.h>
#include <stdlib.h>         /* abs (거리) */

static void manjae_wait(int channel);   /* 규칙 1 정지선 (맨 아래, PO · Motor_Run 이 부름, 12/24) */

/* 원점 숫자 (mm, Y 의 0 = 아래 벽 + 50mm · X 의 0 = 입고대 벽 + 50mm) */
#define Y_UP_PERCENT    80      /* [현장] 원점 중 움직이는 속도 % (safe_x 떼기 · W 500 · 20 으로 가기). X 떼기는 위치를 FRAM 으로만 알아 느리게 · 쉴 때 비킴 · W 500 올라가기 (Motor_Run) */
#define X_MORE_3000     3000    /* [현장] 겹친 두 로봇 FRAM X 가 둘 다 이 이상이면 먼 벽 가까이 → X 작은 로봇이 원점 쪽 (−) 으로 비킴 (12/10 : 1600 → 3000, 3 · 4렉 쪽일 때만) */

/* 입고 · 대기 높이와 방어벽은 PC 설정 (save) : FP 1_2 in_y[1] 입고 W 500 · in_y[2] 대기 20 / FP 13 safe_x 480 · safe_y 340 */

/* 원점 (켤 때 · 시작 · PC I · CLI HOME = 재부팅 뒤 켤 때) : H → 드라이브 알람 리셋 → 드라이브 설정 (6대 따로 다 보냄) → 원점 → W / 못 가면 알람 10. 도착 1 / 실패 0 */
int motor_basic_init(void)
{
    int ok = 1;                         /* 1 = 6대 다 설정됨 */

    state.now = 'H';                  /* 원점 중 → 램프 원점 깜빡 · 화면 원점설정 */
    Log_Debug(LOG_HOME_START);

    /* 드라이브에 남은 알람 풀기 (보드만 재부팅 · 펌웨어 올림이면 드라이브 알람이 남아 있음, 12/10) */
    AM_AlarmReset();                    /* AIM 4대 (X · Y) */
    //TM_AlarmReset(2);                 /* 틸트 A · B (TL57)   [틸트끔] 12/25 : 틸트 알람 때문에 원점을 못 감 → 틸트 줄만 다 주석 (다시 켤 때 Ctrl+Shift+F 로 [틸트끔] 전부 풀기) */
    //TM_AlarmReset(5);                 /* [틸트끔] */
    AM_EStop(0);                        /* AIM 비상정지 풀기 */

    /* 서보 ON : 틸트 → Y → X (하나 실패해도 나머지는 함) */
    //if (TM_Init(2) == 0) { Log_Debug(LOG_HOME_NO_ANSWER, 2); ok = 0; }   /* A 틸트 (TL57, 12/02) [틸트끔] */
    //if (TM_Init(5) == 0) { Log_Debug(LOG_HOME_NO_ANSWER, 5); ok = 0; }   /* B 틸트 (TL57) [틸트끔] */
    if (AM_Init(1) == 0) { Log_Debug(LOG_HOME_NO_ANSWER, 1); ok = 0; }   /* A Y */
    if (AM_Init(4) == 0) { Log_Debug(LOG_HOME_NO_ANSWER, 4); ok = 0; }   /* B Y */
    if (AM_Init(3) == 0) { Log_Debug(LOG_HOME_NO_ANSWER, 3); ok = 0; }   /* A X */
    if (AM_Init(6) == 0) { Log_Debug(LOG_HOME_NO_ANSWER, 6); ok = 0; }   /* B X */

    if (ok && I() && Motor_Stop() == 0) {   /* 설정 다 됨 → 원점 도착 (도중에 알람 · 긴급정지 없었음) */
        state.now = 'W';              /* 대기 → 램프 rfid */
        Log_Debug(LOG_HOME_DONE);
        return 1;
    }

    A_10(0, 0);                        /* 못 감 → 알람 10 (이미 알람이면 그대로) : RESET → RUN 으로 다시 */
    Log_Debug(LOG_HOME_FAIL);
    return 0;
}


/* ── 이동 (12/09 사용자 구조 : 메인 판단 = moving 하나, 12/12 시뮬 1시간 × 200번 부딪힘 · 교착 0) ──
   channel = 1 A (X 모터 3 · Y 모터 1) / 2 B (X 6 · Y 4), 상대 = 3 - channel. 위치 mm
   X 0 = 입고 · 렉 칸 X 는 FP 3 · 5 (기본 1 · 2렉 4열 500 · 3열 1000 · 2열 1500 · 1열 2000 / 3 · 4렉 2500 ~ 4000). 4열도 보통 렉
   상대가 쓰는 곳 = 서 있음 : 그 점 / 움직이는 중 (moving) : 남은 길 토막마다 (12/12) / 내 쪽으로 기울 'T' : 그 X 위아래 전부
   긴급정지 · 알람이 걸리면 기다림은 Motor_Stop 으로 빠짐 (시간 제한 없음, 사용자 12/07) */

#define Y_ALL      9999    /* 위아래 전부 (기둥) */
/* 입고 칸 끝 X = 1 · 2렉 4열 X (save.fp.left_x[4], FP 3) − 10 : 이보다 작으면 입고 칸 (20 · 500 줄 · 입고 X 세로만). 아래 run.c 7곳 "left_x[4] - 10"
   10 = 도착 오차 (12/17) : 0 이면 4열에 선 로더 (칠판 751 ~ 769) 를 입고로 착각 / 10 넘으면 끝 → 4열이 비스듬한 길이 돼 입고 20 로더와 교착 (14:29). 안전거리는 FP 13 safe_x */
#define Y_PER_X_MIN  35   /* [현장] 실제 길 : Y 속도 ÷ X 속도 × 100 가장 느릴 때 (작을수록 상대 밑을 더 떨어져서 지나감. 12/24 45 → 35 : 80 % 속도 시뮬에서 45 는 상대와 278mm 까지 붙음) */
#define Y_PER_X_MAX 120    /* [현장] 실제 길 : Y 속도 ÷ X 속도 × 100 가장 빠를 때 */
/* 방어벽 = 로더 크기 (12/18 사용자 : 폭은 여기 고정, 현장에서는 FP 렉 자리만 옮김. FP 13 은 원점 I() 만 씀) */
#define WALL_X 720   /* [현장] 방어벽 X mm = 날개 끝 ↔ 끝 약 700 + 여유 20. ⚠ 4열 X − 입고 X − 10 넘으면 입고 ↔ 4열 교착 */
#define WALL_Y 330   /* [현장] 방어벽 Y mm = 로더 높이 + 여유. ⚠ 1단 Y − R − 10 넘으면 20 ↔ 1단 교착 */
#define GAP_X  300   /* [현장] 막혀 기다릴 때 방어벽에서 더 떨어져 서는 mm (MI 후보 6 · PO 길 3 · 쏟는 기둥, 천장 없음) */

/* ═══════════════ 길 = 4층 (문제 생기면 이 4개만 봄, 12/17 사용자) ═══════════════
   ① MO                    : 도착? → 길 만들기 → Move_by_way (반복) · 막히면 그 자리에서 기다림
   ② Check_best_way_of_MI  : MI 길 (후보 1 · 2 중 빠른 것, 다 막히면 6)
      Make_4_way           : PO · MO 길 (1 입고 20 → W · 2 W → 곧게 · 5 바깥쪽으로 쏟는 상대를 높이로 피해 감 · 3 W → 상대 앞까지 · 4 렉 쪽 → 곧게)
   ③ Move_by_way           : 점마다 찜 · 출발 · 안 서고 꺾기 · 도착
   ④ Check_Safe_Wall       : 이 토막 가도 되나 (입고 칸 · 틸트 기둥 · 쏟을 자리 · 상대 찜)
      → Is_it_okay_for_move_of_safe_box : 실제 길 (꺾이는 범위까지) 이 네모 밖인가 1 / 0
   도구 (계산만) : x_mm · y_mm (칠판 mm) · tilts_to (기우는 쪽)
   갈 자리 go_x · go_y · 점 개수 way_n · 막힌 시각 wait_start 는 상태판 dual_roder[channel] 에 있음 (함수끼리 안 넘김)
   ⚠ 잠금 (osKernelLock) : MO 가 길 만들기 전에 걸고 → Move_by_way 가 첫 점 찜 뒤 풂 (고르기 · 찜 사이에 상대가 못 끼어듦) */

/* 로더 X 자리 mm (칠판 A_X · B_X 펄스 / 10) : 1 A · 2 B */
static int x_mm(int channel)
{
    if (channel == 1) return A_X.pos / 10;
    return B_X.pos / 10;
}

/* 로더 Y 높이 mm (칠판 A_Y · B_Y 펄스 / 10) : 1 A · 2 B */
static int y_mm(int channel)
{
    if (channel == 1) return A_Y.pos / 10;
    return B_Y.pos / 10;
}

/* 그 로더가 상대 기둥 쪽으로 기우는 렉인가 : 1 / 0   [방향] A 2 · 4렉 · B 1 · 3렉 (12/17 사용자 고침, 시뮬 360시간 교착 · 부딪힘 0. 틀리면 이 두 줄만) */
static int tilts_to(int channel)
{
    if (channel == 1 && (dual_roder[1].rack == 2 || dual_roder[1].rack == 4)) return 1;
    if (channel == 2 && (dual_roder[2].rack == 1 || dual_roder[2].rack == 3)) return 1;
    return 0;
}

/* 고른 길의 꺾는 점 mm ([로더 1 A · 2 B][점 0 ~ WAY_MAX − 1]). Check_best_way_of_MI · Make_4_way 가 적고 Move_by_way 가 따라 감 · 상대 Check_Safe_Wall 이 찜으로 봄 */
#define WAY_MAX  4     /* 꺾는 점 최대 개수 (12/17 곧은 길 : 16 → 4. MI 후보 2 = 점 3개가 가장 많음) */
static int way_x[3][WAY_MAX];
static int way_y[3][WAY_MAX];

/* 도구 · 실제 길이 네모 밖인가 (12/16, 시뮬 dualsim6) : 밖 1 / 안 0
   X · Y 를 같이 출발하면 비스듬히 가다 짧은 축이 먼저 끝나고 곧게 감. Y ÷ X 속도를 정확히 모르니 (Y_PER_X_MIN ~ MAX)
   그 사이 모든 길을 덮는 칸 (출발 · 도착 · 꺾는 점 2개) 이 네모 (left ~ right · low ~ high, 방어벽 더한 것) 와 안 겹치면 밖
   떨어짐 시험 : X 쪽 · Y 쪽 · 비스듬한 줄 3개 (출발 → 도착 · 꺾는 점 0 · 1) 중 하나라도 칸과 네모가 통째로 떨어져 있으면 밖 */
static int Is_it_okay_for_move_of_safe_box(int x0, int y0, int x1, int y1, int left, int right, int low, int high)
{
    int dx = abs(x1 - x0), dy = abs(y1 - y0);                       /* 가는 거리 */
    int sx = 1, sy = 1;                                             /* 가는 방향 */
    int k[2] = {Y_PER_X_MIN, Y_PER_X_MAX};                          /* Y 느림 · 빠름 */
    int px[4], py[4], n = 2;                                        /* 칸 꼭짓점 : 출발 · 도착 · 꺾는 점 2 */
    int all_l = 1, all_r = 1, all_lo = 1, all_hi = 1;               /* 꼭짓점이 다 왼쪽 · 오른쪽 · 아래 · 위 */
    int i, j, nx, ny, d0, p;
    int lo, hi;                                                     /* 칸 꼭짓점이 줄에서 가장 − 쪽 · + 쪽 (출발 = 0) */
    int c, c_lo, c_hi;                                              /* 네모 꼭짓점이 줄에서 가장 − 쪽 · + 쪽 */
    int mid;                                                        /* 비스듬히 → 곧게 로 꺾이는 점 (0번) */

    if (x1 < x0) sx = -1;
    if (y1 < y0) sy = -1;

    /* 0. 실제 길 = 비스듬히 + 곧게 두 토막 → 꺾이는 점에서 나눠 따로 봄 (12/22)
          한 덩어리로 보면 안 지나는 자리까지 막힘 → MI 때 X 가 늦게 출발하던 것 (상대 W · 1열 4단 : 5.2 → 4.6초) */
    if (dx > 10 && dy > 10 && dy * 100 < Y_PER_X_MIN * dx) {        /*    Y 가 먼저 끝남 (가장 느려도) → 그 뒤 옆으로 곧게 */
        mid = x0 + sx * (dy * 100 / Y_PER_X_MIN);
        return Is_it_okay_for_move_of_safe_box(x0, y0, mid, y1, left, right, low, high)
            && Is_it_okay_for_move_of_safe_box(mid, y1, x1, y1, left, right, low, high);
    }
    if (dx > 10 && dy > 10 && dy * 100 > Y_PER_X_MAX * dx) {        /*    X 가 먼저 끝남 (Y 가 가장 빨라도) → 그 뒤 위아래로 곧게 */
        mid = y0 + sy * (Y_PER_X_MAX * dx / 100);
        return Is_it_okay_for_move_of_safe_box(x0, y0, x1, mid, left, right, low, high)
            && Is_it_okay_for_move_of_safe_box(x1, mid, x1, y1, left, right, low, high);
    }
    px[0] = x0;  py[0] = y0;  px[1] = x1;  py[1] = y1;
    if (dx > 10 && dy > 10) {                                       /* 1. 비스듬한 길 : 꺾는 점 2개 + 여유 */
        for (i = 0; i < 2; i++) {
            if (dy * 100 > k[i] * dx) { px[2 + i] = x1;  py[2 + i] = y0 + sy * k[i] * dx / 100; }   /*    X 가 먼저 끝남 → 위아래로 곧게 */
            else { px[2 + i] = x0 + sx * dy * 100 / k[i];  py[2 + i] = y1; }                         /*    Y 가 먼저 끝남 → 옆으로 곧게 */
        }
        n = 4;                                                      /*    여유는 네모에 이미 들어 있음 (WALL_X · WALL_Y, 12/17) */
    }

    for (i = 0; i < n; i++) {                                       /* 2. X 쪽 · Y 쪽 : 칸이 통째로 네모 한쪽 */
        if (px[i] > left) all_l = 0;
        if (px[i] < right) all_r = 0;
        if (py[i] > low) all_lo = 0;
        if (py[i] < high) all_hi = 0;
    }
    if (all_l || all_r || all_lo || all_hi) return 1;
    if (n == 2) return 0;                                           /*    곧은 길은 여기까지 */

    /* 3. 비스듬한 줄 3개 (출발 → 도착 · 꺾는 점 0 · 1) 마다 : 칸 꼭짓점 4개가 다 한쪽 + 네모 꼭짓점 4개가 다 반대쪽이면 밖
          (12/21 : 옛 판은 "칸 쪽" 을 도착점으로 정했는데 도착이 줄 위면 쪽을 거꾸로 골라 비스듬한 길이 네모를 지나도 밖이라고 함
           → 시뮬 12/21 새 숫자 64시간 중 53번 부딪힘. 이 판 = 400시간 교착 · 부딪힘 0) */
    for (i = 1; i < 4; i++) {
        nx = py[i] - y0;  ny = x0 - px[i];                          /*    줄 (출발 → 꼭짓점 i) 의 직각 방향 */
        d0 = x0 * nx + y0 * ny;
        lo = 0;  hi = 0;
        for (j = 1; j < 4; j++) {                                   /*    칸 꼭짓점 (출발은 0) */
            p = px[j] * nx + py[j] * ny - d0;
            if (p < lo) lo = p;
            if (p > hi) hi = p;
        }
        c_lo = left * nx + low * ny - d0;  c_hi = c_lo;             /*    네모 꼭짓점 4개 */
        c = left * nx + high * ny - d0;   if (c < c_lo) c_lo = c;  if (c > c_hi) c_hi = c;
        c = right * nx + low * ny - d0;   if (c < c_lo) c_lo = c;  if (c > c_hi) c_hi = c;
        c = right * nx + high * ny - d0;  if (c < c_lo) c_lo = c;  if (c > c_hi) c_hi = c;
        if (hi <= 0 && c_lo > 0) return 1;                          /*    칸 = − 쪽 · 네모 = + 쪽 */
        if (lo >= 0 && c_hi < 0) return 1;                          /*    칸 = + 쪽 · 네모 = − 쪽 */
    }
    return 0;
}

/* 4층 ④ 방어벽 : 내 길 한 토막 (x0, y0) → (x1, y1) 이 가도 되는 길인가. 됨 1 / 안 됨 0
   ① 입고 칸 규칙 ② 틸트 기둥 ③ 쏟을 자리 ④ 상대 찜 (토막마다) 의 방어벽 (FP 13 safe_x · safe_y)
   상대 찜 = 서 있음 : 그 점 / 움직이는 중 : 지금 자리 → 점 way_now → … → 끝, 토막 하나씩 (12/12 토막 찜)
   내가 기울 기둥을 볼 때는 y0 = -Y_ALL · y1 = Y_ALL 로 부름 (① 안 봄) */
static int Check_Safe_Wall(int channel, int x0, int y0, int x1, int y1)
{
    int other = 3 - channel;
    int k = dual_roder[other].way_now;                          /* 상대가 지금 가는 점 번호 */
    int px = x_mm(other), py = y_mm(other);                     /* 상대 토막 시작 = 지금 자리 (칠판) */
    int nx = px, ny = py;                                       /* 토막 끝 (서 있으면 시작과 같음 = 한 점) */
    int left, right, low, high;                                 /* 네모 왼 · 오른 X · 아래 · 위 Y */
    int cx;                                                     /* 틸트 기둥 X (상대가 쏟을 자리) */
    int dx = abs(x1 - x0), dy = abs(y1 - y0);                   /* 내 토막 X · Y 거리 */
    int i;                                                      /* ⓪ 상대 찜 점 번호 */

    /* ⓪ 내가 PO 로 렉에 마지막 도착하는 토막이면 : 내가 쏟을 자리도 비었나 (12/17 : Make_4_way 의 target_ok 를 여기로 = 기다림 · 지나감 판단은 이 함수만)
       내 쪽으로 기울 렉 = 그 X 기둥 위아래 전부 / 쏟을 때 올라갈 자리 = 단 → 단 + FP 7 */
    if (dual_roder[channel].now_doing == CMD_PO && x1 == dual_roder[channel].go_x && y1 == dual_roder[channel].go_y) {
        if (tilts_to(channel) && Check_Safe_Wall(channel, x1, -Y_ALL, x1, Y_ALL) == 0) return 0;
        if (save.fp.tilting_y > 0 && Check_Safe_Wall(channel, x1, y1, x1, y1 + save.fp.tilting_y) == 0) return 0;
        /* 내가 상대 기둥 쪽으로 기울 때만 (A 2 · 4렉 / B 1 · 3렉) : 쏟을 X 에서 1020 (방어벽 + GAP_X) 안에 상대 (지금 자리 + 남은 찜 점) 가 있으면 높이가 달라도 안 들어감 → 상대 뒷열 (길 3) 에서 기다림
           (입고 칸 안에만 있으면 봐줌). 12/25 저녁 사용자 : 둘 다 자기 기둥 쪽 (A 1 · 3 / B 2 · 4) 이고 단이 다르면 안 기다리고 같이 쏟음 */
        left = px;  right = px;
        if (dual_roder[other].moving) {
            for (i = k; i < dual_roder[other].way_n; i++) {
                if (way_x[other][i] < left) left = way_x[other][i];
                if (way_x[other][i] > right) right = way_x[other][i];
            }
        }
        if (tilts_to(channel) && right >= save.fp.left_x[4] - 10 && right > x1 - WALL_X - GAP_X && left < x1 + WALL_X + GAP_X) return 0;
    }

    /* ━━ ① 입고 칸 (X < 4열 X − 10) 에 닿는 토막은 아래 셋 중 하나만 됨 (12/15 사용자 : 2 · 3 · 4단 높이로 입고 위를 지나면 안 됨)
          ㄱ 입고 X 에서 위아래 (R ↔ W) / ㄴ 20 줄 · 500 줄로 옆으로 / ㄷ 칸 밖에서 높이를 다 맞추고 (Y 가장 느려도) 20 · 500 줄로 들어옴
          (12/17 : 옛 꺾는 점 계산 25줄과 결과 같음, 파이썬 40만 토막 비교 차이 0)
          12/21 저녁 사용자 : MI 도 이 규칙을 봄 (입고 칸에 들어설 때 늘 R 높이). 낮 판 "MI 예외" 는 입고 위를 2 ~ 4단 높이로 지나가서 지움 ━━ */
    if (dy < Y_ALL && (x0 < save.fp.left_x[4] - 10 || x1 < save.fp.left_x[4] - 10)
        && (dx > 10 || x1 > save.fp.in_x + 15)                                                       /*    ㄱ 아님 */
        && (dy > 10 || (abs(y1 - save.fp.in_y[2]) > 15 && abs(y1 - save.fp.in_y[1]) > 15))           /*    ㄴ 아님 */
        && (x0 < save.fp.left_x[4] - 10 || x0 - dy * 100 / Y_PER_X_MIN < save.fp.left_x[4] - 10
            || (abs(y1 - save.fp.in_y[2]) > 15 && abs(y1 - save.fp.in_y[1]) > 15))                  /*    ㄷ 아님 */
        && (y1 > y0 || y1 > save.fp.in_y[1] + 10 || y1 < save.fp.in_y[2] - 10                        /*    ㄹ 아님 (12/18 · 12/21 밤 되살림) : 내려가며 끝이 W ~ R 사이 */
            || (y0 > save.fp.in_y[1] + 10                                                            /*       · 칸 끝을 W 아래로 지나면 (Y 가장 느려도) 칸 안 비스듬히 됨 */
                && x0 - (y0 - save.fp.in_y[1]) * 100 / Y_PER_X_MIN < save.fp.left_x[4] - 10))) return 0;

    if (dual_roder[other].moving == 0 && abs(y1 - y0) <= 10
        && ((x0 >= px && x1 > x0) || (x0 <= px && x1 < x0))) return 1;   /* 서 있는 상대에게서 같은 높이로 옆으로 멀어짐 = 늘 됨 (12/17 : 같은 열 위 로더가 MI 로 옆으로 빠짐) */

    /* 봐줌 : 앞질러 들어감 (12/12 사용자 ⑤, 12/17 : MI 길에서 옮김) : 내가 MI 로 20 줄을 감 · 상대가 입고에서 W 로 올라가는 중 (CMD_MO)
       · 내가 상대 방어벽까지 올 동안 상대가 다 올라감 (남은 높이 × 2 + 100mm, 시뮬 × 1.3 도 0) → 상대 네모 (④) 안 봄 */
    if (dual_roder[channel].now_doing == CMD_MI && dual_roder[other].now_doing == CMD_MO && px < save.fp.left_x[4] - 10
        && abs(y0 - dual_roder[channel].go_y) <= 10 && abs(y1 - dual_roder[channel].go_y) <= 10
        && x_mm(channel) - px - WALL_X >= 100
        && x_mm(channel) - px - WALL_X >= (dual_roder[channel].go_y + WALL_Y - py) * 2 + 100) return 1;

    /* ② 틸트 기둥 (12/15) : 상대가 내 쪽으로 쏟을 렉 → 쏟을 자리 X ± 방어벽을 위아래 전부 막음 (사용자 : 기둥 앞 방어벽 밖에서 기다렸다 쏟기 끝나면 지나감)
       PO 받은 순간부터 (CMD_PO, 아직 가는 중) : 쏟을 자리 = 목표 X (Motor_Run 이 받자마자 적음). 이미 기둥 안이면 나가는 길은 됨 (보통 방어벽만)
       쏟는 중 ('T') : 가는 중이면 목표 X · 서 있으면 지금 X. 이미 안이면 같은 높이로 같은 쪽으로 멀어지는 토막만 됨 (가운데를 넘어가면 안 됨)
       (옛 : 'T' 때만 · 지금 자리 → 곧 쏟을 열로 미리 들어가 그 안에서 기다림. 시뮬 90시간 쏟기 부딪힘 0)
       12/21 (보드 16:07 PO 3_2_2 쏟는 중 · PO 4_1_4 지나가다 부딪힘) : 쏟는 중 'T' · 쏟기 끝 'O' 이면 기우는 쪽 상관없이 막음 → 에이징에서 늘 멈춤
       12/24 사용자 : 상대가 내 쪽으로 기울 때만 (L 2 · 4렉 / R 1 · 3렉) 막음. 바깥쪽 (L 1 · 3 / R 2 · 4) 이면 ③ 쏟을 자리 · ④ 상대 자리의 높이 330 만 보고 지나감 */
    if ((x0 >= save.fp.left_x[4] - 10 || x1 >= save.fp.left_x[4] - 10)       /* 12/21 밤 : 입고 칸 안 토막 (R ↔ W 세로) 은 안 봄 = 4열 쏟는 중에도 R → W 바로 */
        && (px >= save.fp.left_x[4] - 10 || py >= save.fp.in_y[1] - 10 || x_mm(channel) >= save.fp.left_x[4] - 10)   /* 12/24 사용자 : 늘 W 로더가 먼저 나감 = 둘 다 입고에 있고 상대가 아직 W 아래 (20) 면 상대 기둥 안 봄 (서로 기다려 시작할 때 멈추던 것) */
        && tilts_to(other)
        && (dual_roder[other].now_doing == 'T' || dual_roder[other].now_doing == 'O' || dual_roder[other].now_doing == CMD_PO)) {
        cx = px;
        if (dual_roder[other].moving || dual_roder[other].now_doing == CMD_PO) cx = dual_roder[other].go_x;
        left = x0;  right = x1;  if (x1 < x0) { left = x1;  right = x0; }
        if (left < cx + WALL_X + GAP_X && right > cx - WALL_X - GAP_X) {   /* 내 토막이 기둥에 걸림 (12/21 사용자 : 방어벽 + GAP_X = 1020) */
            if (abs(x0 - cx) >= WALL_X + GAP_X) return 0;               /*    밖에서 들어감 = 안 됨 (안에서 나가는 것만 됨) */
            if (dual_roder[other].now_doing == 'T' && dy > 10) return 0;              /*    쏟는 중 : 같은 높이로만 나감 */
            if (dual_roder[other].now_doing == 'T' && x0 > cx && x1 <= x0) return 0;  /*    쏟는 중 · 기둥 오른쪽 : 오른쪽으로만 (가운데 못 넘음) */
            if (dual_roder[other].now_doing == 'T' && x0 < cx && x1 >= x0) return 0;  /*    쏟는 중 · 기둥 왼쪽 : 왼쪽으로만 */
        }
    }

    /* ③ 쏟을 자리 (12/16 사용자) : 상대가 'T' 면 단 높이 ~ 단 + FP 7 (올라가 쏟는 자리) 도 찜 (가는 중 · 서 있음 다) */
    if (dual_roder[other].now_doing == 'T'
        && Is_it_okay_for_move_of_safe_box(x0, y0, x1, y1, dual_roder[other].go_x - WALL_X, dual_roder[other].go_x + WALL_X,
                    dual_roder[other].go_y - WALL_Y, dual_roder[other].go_y + save.fp.tilting_y + WALL_Y) == 0) return 0;

    /* ④ 상대 찜 네모 (토막마다) : 알아서 피하기의 바탕 */
    for (;;) {
        if (dual_roder[other].moving == 1 && k < dual_roder[other].way_n) { nx = way_x[other][k];  ny = way_y[other][k]; }
        left = px;  right = nx;  if (nx < px) { left = nx;  right = px; }   /* 상대 토막 네모 */
        low  = py;  high  = ny;  if (ny < py) { low  = ny;  high  = py; }
                                                                /* (12/17 : 'T' 면 위아래 전부 줄 지움 = ② 기둥이 이미 봄) */
        if (Is_it_okay_for_move_of_safe_box(x0, y0, x1, y1, left - WALL_X, right + WALL_X, low - WALL_Y, high + WALL_Y) == 0) return 0;   /* 내 실제 길이 이 네모 방어벽 안 = 막힘 (12/16 : 두 끝점만 → 실제 길) */

        if (dual_roder[other].moving == 0) return 1;            /* 서 있음 = 한 점만 봄 */
        if (k >= dual_roder[other].way_n - 1) return 1;         /* 마지막 토막까지 다 봄 = 지나감 */
        px = nx;  py = ny;  k++;                                /* 다음 토막 */
    }
}

/* 4층 ② MI 길 (12/12 사용자, 12/17 : 옛 Way_of_best_MI + find_way 의 MI 고르기를 한 곳에) : 점을 way_x · way_y 에 적음 → 점 개수 / 0 = 막힘
   way 0 = 고르기 (MO 가 부름) : 1 → 2 → 6 차례로 되는 것
   way 1 · 2 · 6 = 그 후보 점만 적음
   1 = 대각선으로 입고 (입고 칸은 W 아래로만) / 2 = 밑에 상대 → 그 높이로 옆 → R → 입고 (12/22) / 6 = 둘 다 막힘 → 위면 20 까지만 · 20 이면 3 · 4렉만 1 · 2렉 1열 X 까지 (12/17)
   누가 먼저 MI 인지는 안 봄 : 먼저 출발한 로더가 먼저 (12/22 사용자 : 순서 바꾸던 ⑤ ⑥ 지움). 잠금은 MO 가 걸어 둠 */
static int Check_best_way_of_MI(int channel, int way)
{
    int other = 3 - channel;
    int go_x = dual_roder[channel].go_x, go_y = dual_roder[channel].go_y;   /* 입고 자리 (MO 가 적음) */
    int now_x = x_mm(channel);                                      /* 내 자리 */
    int now_y = y_mm(channel);
    int n = 0, i;
    int stop_x;                                                     /* 설 X (후보 6) */

    /* 앞질러 들어감은 Check_Safe_Wall 이 봄 (12/17 : 기다림 · 지나감 판단은 그 함수만) */
    switch (way) {

    /* ━━ 0 : 고르기 — 1 이 되면 1 · 아니면 2 · 둘 다 막히면 6 (12/17 사용자 : 시간 비교 · 벌점 지움 = 누가 먼저 MI 인지는 Motor_Request 규칙 13) ━━ */
    case 0:
        n = Check_best_way_of_MI(channel, 1);
        if (n == 0) n = Check_best_way_of_MI(channel, 2);
        if (n == 0) n = Check_best_way_of_MI(channel, 6);
        return n;
    /* ━━ 1 : 입고로 — 한 번에 대각선 → (안 되면) 대각선으로 4열 끝 · R → 입고 → (안 되면) Y 먼저 → 입고 ━━ */
    case 1:
        if (now_x <= go_x + 20) {                                   /*    이미 입고 X 위 (W → 20 등) : 바로 20 으로 */
            way_x[channel][n] = go_x;  way_y[channel][n] = go_y;  n++;
            break;
        }
        way_x[channel][0] = go_x;  way_y[channel][0] = go_y;        /*    12/18 사용자 : 먼저 한 번에 (지금 자리 → 입고 20, X · Y 같이) */
        if (Check_Safe_Wall(channel, now_x, now_y, go_x, go_y)) return 1;   /*    입고 칸 규칙 · 상대 방어벽 되면 이것 */
        if (now_x > save.fp.left_x[4] && abs(now_y - go_y) > now_x - (save.fp.left_x[4] - 10)) {   /*    12/22 사용자 : Y 가 더 오래 걸리면 처음부터 대각선 (4열 끝, R) → W 아래가 되는 순간 X 를 입고로 (Move_by_way 꺾기) */
            way_x[channel][0] = save.fp.left_x[4] - 10;  way_y[channel][0] = go_y;
            way_x[channel][1] = go_x;                    way_y[channel][1] = go_y;
            if (Check_Safe_Wall(channel, now_x, now_y, way_x[channel][0], go_y)
                && Check_Safe_Wall(channel, way_x[channel][0], go_y, go_x, go_y)) return 2;
        }
        if (abs(now_y - go_y) > 10) {                             /*    아니면 (낮은 단 = Y 가 먼저 끝나 4열 끝에서 서게 됨) Y 먼저 출발 → 내려가다 들어가도 되는 높이가 되는 순간 X 를 입고까지 한 번에 */
            way_x[channel][n] = now_x;  way_y[channel][n] = go_y;  n++;
        }
        way_x[channel][n] = go_x;  way_y[channel][n] = go_y;  n++;  /*    입고 */
        break;

    /* ━━ 2 : 비켜 가기 (12/22 사용자) — 밑에 상대가 있어 못 내려가면 그 높이로 4열 끝까지 옆으로 → 상대를 벗어나는 순간 Y 를 R 로 한 번에 → 입고 ━━
       ⚠ Y 는 달리는 중에 새 목표를 보내지 않음 : y_move 가 출발 신호 (DI4) 를 먼저 꺼서 드라이브가 감속 없이 급정거 (AIM 매뉴얼 73쪽, 보드 "확 확 확") */
    case 2:
        if (now_x <= save.fp.left_x[4]) return 0;                   /*    4열 · 입고 위 = 옆으로 갈 것 없음 */
        if (now_y <= go_y + 10) return 0;                          /*    이미 20 = 내려갈 것 없음 */
        if (x_mm(other) - now_x > WALL_X) return 0;                 /*    상대가 먼 벽 쪽으로 떨어져 있음 = 밑에 없음 */
        way_x[channel][n] = save.fp.left_x[4] - 10;  way_y[channel][n] = now_y;  n++;   /*    그 높이로 옆 */
        way_x[channel][n] = save.fp.left_x[4] - 10;  way_y[channel][n] = go_y;   n++;   /*    R 로 (벗어나는 순간 출발 = Move_by_way 꺾기) */
        way_x[channel][n] = go_x;                    way_y[channel][n] = go_y;   n++;   /*    입고 */
        break;

    /* ━━ 6 : 1 · 2 가 막힘 = 앞 로더 바로 뒷열 (FP 열 자리) 에 R 높이로 가서 기다림 → 앞이 비면 더 가까운 열 → 입고 (12/25) ━━ */
    case 6:
        if (now_x <= go_x + 20) return 0;                           /*    이미 입고 위 = 1 만 */
        stop_x = now_x;                                             /*    [구역] 지금 갈 수 있는 열 중 입고에 가장 가까운 열 (앞 로더 바로 뒷열, 12/25 사용자) */
        for (i = 1; i <= 8; i++) {
            if (now_x - save.fp.left_x[i] > 50 && save.fp.left_x[i] < stop_x
                && Check_Safe_Wall(channel, now_x, now_y, save.fp.left_x[i], go_y)) stop_x = save.fp.left_x[i];
        }
        way_x[channel][0] = stop_x;  way_y[channel][0] = go_y;
        if (stop_x < now_x) return 1;                               /*    그 열로 X · Y 같이 */
        if (abs(now_y - go_y) <= 10) return 0;                      /*    갈 열 없음 · 이미 20 = 그 자리에서 기다림 */
        n = 1;                                                      /*    갈 열 없음 = 제자리에서 20 까지만 */
        break;
    default:
        return 0;                                                   /*    3 ~ 5 = 안 씀 */
    }

    /* 토막마다 방어벽 (내 자리 → 점 0 → 점 1 …) */
    if (Check_Safe_Wall(channel, now_x, now_y, way_x[channel][0], way_y[channel][0]) == 0) return 0;
    for (i = 1; i < n; i++) {
        if (Check_Safe_Wall(channel, way_x[channel][i - 1], way_y[channel][i - 1], way_x[channel][i], way_y[channel][i]) == 0) return 0;
    }
    return n;
}

/* 4층 ② PO · MO 길 (12/17 : 옛 find_way 의 렉 부분) : 길 1 ~ 4 + 피해 가는 길 5 (12/24) 중 지금 맞는 하나를 way_x · way_y 에 적음 → 점 개수 / 0 = 막힘 (그 자리에서 기다림)
   막는 로더가 없으면 곧게 (X · Y 같이) · 있으면 최대한 간 뒤 기다림 → 풀리면 마저. 잠금은 MO 가 걸어 둠 */
static int Make_4_way(int channel)
{
    int other = 3 - channel;
    int go_x = dual_roder[channel].go_x, go_y = dual_roder[channel].go_y;   /* 갈 자리 (MO 가 적음) */
    int x = x_mm(channel), y = y_mm(channel);                       /* 내 자리 */
    int stop_x, i;                                                  /* 길 3 : 설 X · 열 번호 */
    int zone;                                                       /* 길 3 : 설 열 X (0 = 없음, 12/25) */

    /* PO 의 "내가 쏟을 자리 비었나" 는 Check_Safe_Wall ⓪ 이 봄 (목표로 가는 토막일 때, 12/17) */

    /* ━━ 길 1 : 입고 20 → W 500 까지만 (W 에서 다시 고름. 12/15 : 상대가 쏟는 중이어도 W 까지는 올라와서 기다림) ━━ */
    if (x < save.fp.left_x[4] - 10 && y < save.fp.in_y[1] - 10) {
        if (Check_Safe_Wall(channel, x, y, x, save.fp.in_y[1]) == 0) return 0;
        way_x[channel][0] = x;  way_y[channel][0] = save.fp.in_y[1];
        return 1;
    }

    /* W 500 : 입고 칸 끝 (4열 X − 10) 을 W 높이로 먼저 (점 0, Move_by_way 가 안 서고 지나감) */
    if (x < save.fp.left_x[4] - 10) {
        if (Check_Safe_Wall(channel, x, y, save.fp.left_x[4] - 10, y) == 0) return 0;   /* W 줄 막힘 = W 에서 기다림 */
        way_x[channel][0] = save.fp.left_x[4] - 10;  way_y[channel][0] = y;

        /* ━━ 길 2 : W → 목표까지 곧게 (X · Y 같이) ━━
           12/24 : X 는 안 서고 지나가고 Y 는 그 뒤에 출발 → 실제 길은 곧은 선보다 낮음 (밑의 로더를 스침)
           → Y 가 가장 늦을 때 (W 높이로 목표 X 까지 → 위로) 도 비어 있어야 감. 안 되면 길 5 · 길 3 */
        if (Check_Safe_Wall(channel, save.fp.left_x[4] - 10, y, go_x, go_y)
            && Check_Safe_Wall(channel, save.fp.left_x[4] - 10, y, go_x, y)
            && Check_Safe_Wall(channel, go_x, y, go_x, go_y)) {
            way_x[channel][1] = go_x;  way_y[channel][1] = go_y;
            return 2;
        }

        /* ━━ 길 5 : 곧은 길이 막힘 + 상대가 바깥쪽 렉 (L 1 · 3 / R 2 · 4) 에서 쏟는 중 · 쏟기 끝 → 높이 · 폭으로 피해 지나감 (12/24 사용자) ━━
           ㄱ 상대가 위 : W 높이로 상대 밑을 다 지난 뒤 올라감 / ㄴ 상대가 아래 : 상대 앞에서 목표 높이로 먼저 올라간 뒤 위로 지나감. 둘 다 막히면 아래 길 3
           [숫자] 상대 X 에서 방어벽 + 15 (도착 오차 10 보다 조금 더) */
        if ((dual_roder[other].now_doing == 'T' || dual_roder[other].now_doing == 'O') && tilts_to(other) == 0) {
            stop_x = dual_roder[other].go_x + WALL_X + 15;          /*    ㄱ 상대를 다 지난 X */
            if (stop_x < go_x && Check_Safe_Wall(channel, x, y, stop_x, y) && Check_Safe_Wall(channel, stop_x, y, go_x, go_y)) {
                way_x[channel][0] = stop_x;  way_y[channel][0] = y;   /*    X 는 목표까지 안 서고 한 번에 · 이 점을 지나면 Y 출발 (Move_by_way) */
                way_x[channel][1] = go_x;    way_y[channel][1] = go_y;
                return 2;
            }
            stop_x = dual_roder[other].go_x - WALL_X - 15;          /*    ㄴ 상대 바로 앞 X */
            if (stop_x > save.fp.left_x[4] - 10 && stop_x < go_x
                && Check_Safe_Wall(channel, save.fp.left_x[4] - 10, y, stop_x, go_y) && Check_Safe_Wall(channel, stop_x, go_y, go_x, go_y)) {
                way_x[channel][1] = stop_x;  way_y[channel][1] = go_y;
                way_x[channel][2] = go_x;    way_y[channel][2] = go_y;
                return 3;
            }
        }

        /* ━━ 길 3 : W → 막힘 + 먼 렉 (1 · 2렉 1 · 2열 · 3 · 4렉, 12/17 사용자 장면 1) → 상대 앞까지 가서 기다림 ━━
           설 열 = 상대가 지나갈 X 중 입고에 가장 가까운 것 (서 있으면 지금 자리) 의 바로 뒷열 (방어벽 밖). 높이 = W (12/18 · 12/25) */
        if (go_x <= save.fp.left_x[3]) return 0;                    /*    1 · 2렉 3 · 4열 = W 에서 기다림 */
        stop_x = x_mm(other);
        if (dual_roder[other].moving) {
            for (i = dual_roder[other].way_now; i < dual_roder[other].way_n; i++) {
                if (way_x[other][i] < stop_x) stop_x = way_x[other][i];
            }
        }
        stop_x = stop_x - WALL_X;                                   /*    상대 방어벽 밖 */
        if (stop_x > go_x) stop_x = go_x;                           /*    목표 열을 넘지 않음 */
        zone = 0;                                                   /*    [구역] 그 안에서 갈 수 있는 가장 먼 열 (앞 로더 바로 뒷열, 12/25 사용자) */
        for (i = 1; i <= 8; i++) {                                  /*    높이 = 늘 W (12/18 사용자 : 목표 높이로 가서 기다리면 20 줄을 막아 교착) */
            if (save.fp.left_x[i] <= stop_x && save.fp.left_x[i] > zone
                && Check_Safe_Wall(channel, save.fp.left_x[4] - 10, y, save.fp.left_x[i], y)) zone = save.fp.left_x[i];
        }
        if (zone == 0) return 0;                                    /*    갈 열 없음 = W 에서 기다림 */
        way_x[channel][1] = zone;  way_y[channel][1] = y;
        return 2;
    }

    /* ━━ 길 4 : 렉 쪽 → 목표까지 곧게 (X · Y 같이). 막히면 그 자리에서 기다림 → 비는 순간 한 번에 (12/17 사용자 : 살짝 비켜 가기 안 함) ━━ */
    if (Check_Safe_Wall(channel, x, y, go_x, go_y) == 0) return 0;
    way_x[channel][0] = go_x;  way_y[channel][0] = go_y;
    return 1;
}

/* 4층 ③ 점마다 가기 : 찜 → 출발 → 안 서고 꺾기 → 도착. 들어올 때 잠금 걸려 있음 (MO) */
static void Move_by_way(int channel, uint8_t x_id, uint8_t y_id, int speed)
{
    int *wx = way_x[channel], *wy = way_y[channel];                 /* 찾은 점 */
    int n = dual_roder[channel].way_n;                              /* 점 개수 */
    int i, corner;                                                  /* 점 번호 · 꺾기 (1 = X 만 출발 · 2 = Y 만 출발) */
    uint32_t waited, t0;                                            /* 막혔던 시각 (로그) · 꺾기 기다림 시작 */
    uint32_t kick_t;                                                /* X 이동을 마지막으로 보낸 시각 (1초 안 움직이면 또, 12/25) */
    int x_start;                                                    /* X 출발 자리 mm (움직였나 보기) */

    dual_roder[channel].moving = 1;                                 /* 움직이는 중 */
    if (dual_roder[channel].now_doing == CMD_PO && wx[n - 1] == dual_roder[channel].go_x && wy[n - 1] == dual_roder[channel].go_y)
        dual_roder[channel].now_doing = 'T';                        /* PO 가 렉으로 마지막 출발 = 'T' */

    for (i = 0; i < n && Motor_Stop() == 0; i++) {

        /* ── 찜 : 지금 자리 → 점 i → … → 끝 (지나간 토막은 바로 풀림) ── */
        dual_roder[channel].way_now = i;
        waited = dual_roder[channel].wait_start;
        dual_roder[channel].wait_start = 0;                         /*    출발 = 안 기다림 */
        osKernelUnlock();
        if (waited) Log_Debug(LOG_WAIT_GO, 'A' + channel - 1, (unsigned long)(osKernelGetTickCount() - waited));   /* 기다림 끝 로그 (잠금 밖) */

        /* ── 출발 : X · Y 같이 (X 는 바뀔 때만 : Y 만이면 x_move 120ms 안 기다림) ──
           입고에서 나갈 때 (첫 점 = 입고 칸 끝 또는 상대를 지난 X (길 5 ㄱ) · 같은 높이 · 다음 점이 더 오른쪽) 는 첫 점에서 안 멈춤 : X 를 다음 점까지 한 번에 → 첫 점 X 를 지나면 Y */
        corner = 0;
        if (i == 0 && n > 1 && x_mm(channel) < save.fp.left_x[4] - 10 && wx[0] >= save.fp.left_x[4] - 10
            && abs(y_mm(channel) - wy[0]) <= 10 && wx[1] > wx[0]) corner = 1;   /* 12/17 : 4열 (760) 도 다른 열처럼 안 멈춤 · 12/24 : 길 5 ㄱ 도 */
        if (corner) {
            A_05(x_move(x_id, X_MM(wx[1]), speed));                 /*    X 는 다음 점까지 한 번에 */
            t0 = osKernelGetTickCount();
            kick_t = t0;
            x_start = x_mm(channel);
            while (Motor_Stop() == 0 && x_mm(channel) < wx[0]) {
                if (osKernelGetTickCount() - t0 > MOVE_MS) A_05(0);  /*    첫 점을 못 지나감 = 알람 05 (Y 를 먼저 움직이면 안 됨) */
                if (osKernelGetTickCount() - kick_t > 1000 && abs(x_mm(channel) - x_start) < 2) {   /*    1초 지나도 X 가 그대로 = 출발 신호 놓침 → 다시 보냄 (12/25 : 전엔 Y 도 안 올라가고 30초 뒤 알람 05) */
                    Log_Debug(LOG_RETRIG, x_id, (long)X_MM(x_mm(channel)));
                    x_move(x_id, X_MM(wx[1]), speed);
                    kick_t = osKernelGetTickCount();
                }
                osThreadFlagsWait(BOARD_NEW, osFlagsWaitAny, 2 * MOTOR_MS);
            }
            i = 1;
            dual_roder[channel].way_now = 1;                        /*    찜은 끝 뒤 토막만 (R 이 바로 W 로 올라올 수 있음) */
            A_06(y_move(y_id, Y_MM(wy[i]), speed));
        }
        else {
            if (abs(x_mm(channel) - wx[i]) >= 10) A_05(x_move(x_id, X_MM(wx[i]), speed));
            A_06(y_move(y_id, Y_MM(wy[i]), speed));
        }

        /* ── 안 서고 꺾기 (12/16) : 점 i 도착 전, 칠판 새로 올 때마다 ──
           다음 토막에서 바뀌는 축은 이미 섰고 나머지 축은 같은 목표 + 입고 칸 규칙 · 상대 방어벽 밖 (Check_Safe_Wall) → 그 축 바로 출발 (점 i 건너뜀)
           [숫자] 섰다 = 10mm 안 · 기다림 제한 MOVE_MS */
        t0 = osKernelGetTickCount();
        while (i + 1 < n && Motor_Stop() == 0 && osKernelGetTickCount() - t0 < MOVE_MS) {
            if (abs(x_mm(channel) - wx[i]) < 10 && abs(y_mm(channel) - wy[i]) < 10) break;   /*    점 i 도착 = 꺾을 것 없음 */
            corner = 0;
            if (abs(wx[i + 1] - wx[i]) > 10 && abs(x_mm(channel) - wx[i]) < 10) corner = 1;   /*    다음에 X 움직임 · X 섰음 (12/21 밤 : 다음이 비스듬해도 = Y 도 같이) */
            if (abs(wy[i + 1] - wy[i]) > 10 && abs(wx[i + 1] - wx[i]) <= 10 && abs(y_mm(channel) - wy[i]) < 10) corner = 2;   /*    다음은 Y 만 · Y 섰음 */
            osKernelLock();                                         /*    보기 → 찜 한 번에 */
            if (corner && Check_Safe_Wall(channel, x_mm(channel), y_mm(channel), wx[i + 1], wy[i + 1])) {
                i = i + 1;
                dual_roder[channel].way_now = i;
            }
            else corner = 0;
            osKernelUnlock();
            if (corner == 1) A_05(x_move(x_id, X_MM(wx[i]), speed));
            if (corner == 1 && abs(wy[i] - wy[i - 1]) > 10) A_06(y_move(y_id, Y_MM(wy[i]), speed));   /*    다음이 비스듬하면 Y 도 새 목표 */
            if (corner == 2) A_06(y_move(y_id, Y_MM(wy[i]), speed));
            if (corner) t0 = osKernelGetTickCount();
            else osThreadFlagsWait(BOARD_NEW, osFlagsWaitAny, 2 * MOTOR_MS);
        }

        /* ── 도착 (못 가면 알람 05 · 06) ── */
        A_05(AM_Arrive(x_id, X_MM(wx[i])));
        A_06(AM_Arrive(y_id, Y_MM(wy[i])));
        osKernelLock();                                             /*    다음 점 찜도 잠금 안에서 */
    }
    osKernelUnlock();
    dual_roder[channel].moving = 0;
}

/* ── 동작 (threeD MI · MO · PO 모양 : 블록 한 줄씩, 결과는 끝에 Motor_Stop 한 번) ──
   움직임 몸통 = MO 하나. MI = 입고 자리로 MO · PO = 렉으로 MO + 쏟기 (12/11 사용자)
   긴급정지 · 알람이면 그 뒤 모터 함수 · 기다림이 알아서 안 함 (문 2, status.c Motor_Stop)
   모터 주소 (x_id · y_id · t_id) 는 Motor_Run 이 정해서 넘김 : A = X 3 · Y 1 · 틸트 2 / B = X 6 · Y 4 · 틸트 5 */

/* 출고 = 움직임 몸통 (4층 ① 메인, 12/17 : 옛 moving 을 여기로) : (x, y) 로. 길이 비면 가고 막히면 그 자리에서 기다림 (MI 도 이걸로)
   도착 (±10mm) 까지 : 길 (MI = Check_best_way_of_MI · PO · MO = Make_4_way) → Move_by_way 로 감 → 되풀이 */
int MO(int channel, uint8_t x_id, uint8_t y_id, uint8_t t_id, int x, int y, int lift_speed, int tilt_speed, int delay, int return_delay, int tilt_angle)
{
    int other = 3 - channel;
    int found;                                                      /* 찾은 점 개수 (0 = 막힘) */
    int first;                                                      /* 1 = 이번이 처음 막힘 (로그) */

    if (Motor_Stop()) return 0;                                     /* 긴급정지 · 알람이면 안 함 (큐에 남은 명령이 'E' · 'A' 를 'R' 로 지우지 않게, 12/23) */
    if (state.now == 'S') state.prev = 'R';                         /* 0. 기계 운전 (출발 직전에 일시정지 눌림 : 풀면 운전, 첫 정지선에서 섬) */
    else state.now = 'R';
    dual_roder[channel].go_x = x;                                   /*    갈 자리 : 받자마자 (상대가 쏟을 기둥을 미리 봄, 출발 대기 동안 옛 목표가 안 남게) */
    dual_roder[channel].go_y = y;
    dual_roder[channel].wait_start = 0;
    osDelay(delay);                                                 /* 1. 출발 대기 */
    //A_07(TM_C(t_id, tilt_speed));                                 /* 2. 틸트 가운데 [틸트끔] ⚠ 켜기 전에 손으로 가운데 (기운 채 움직이면 부딪힘) */
    while (Motor_Stop() == 0 && (abs(x_mm(channel) - x) > 10 || abs(y_mm(channel) - y) > 10)) {   /* 4. 도착 (±10mm) 까지 */
        osKernelLock();                                             /*    길 고르기 → 찜 한 번에 (상대 태스크가 못 끼어듦. Move_by_way 가 첫 찜 뒤 풂) */
        if (dual_roder[channel].now_doing == CMD_MI) found = Check_best_way_of_MI(channel, 0);   /*    MI 길 */
        else found = Make_4_way(channel);                                                        /*    PO · MO 길 */
        if (found) {
            dual_roder[channel].way_n = found;
            Move_by_way(channel, x_id, y_id, lift_speed);           /*    그 길로 감 */
            continue;
        }

        /* 막힘 : 처음이면 막힌 시각 · 로그 한 줄 (상대 움직임 · 쏟음 · 서 있음) → 조금 기다림
           [숫자] MI 20ms 마다 / 렉 칠판 새로 올 때 (약 60ms, 찾기가 무거워 20ms 마다면 CPU 를 다 씀) */
        first = 0;
        if (dual_roder[channel].wait_start == 0) {
            dual_roder[channel].wait_start = osKernelGetTickCount();   /*    상대가 벌점 볼 때도 씀 */
            first = 1;
        }
        osKernelUnlock();
        if (first && dual_roder[other].moving) Log_Debug(LOG_WAIT, 'A' + channel - 1, 'A' + other - 1, "moving", x_mm(other), y_mm(other));
        else if (first && dual_roder[other].now_doing == 'T') Log_Debug(LOG_WAIT, 'A' + channel - 1, 'A' + other - 1, "tilting", x_mm(other), y_mm(other));
        else if (first) Log_Debug(LOG_WAIT, 'A' + channel - 1, 'A' + other - 1, "standing", x_mm(other), y_mm(other));
        if (dual_roder[channel].now_doing == CMD_MI) osDelay(20);
        else osThreadFlagsWait(BOARD_NEW, osFlagsWaitAny, 2 * MOTOR_MS);
    }
    if (dual_roder[channel].now_doing == CMD_MI) return Motor_Stop() == 0;   /* 5. MI 는 정지선 없음 : 멈춤 'S' (일시정지 · 카드 없음) 이어도 입고 → W 까지 올라와서 섬 (규칙 2, 12/24 사용자, 올라가기 = Motor_Run) */
    Pause_Wait();                                                   /*    정지선 : PO · MO 는 렉까지 와서 안 쏟고 섬 */
    return Motor_Stop() == 0;                                       /* 긴급정지 · 알람 없었으면 성공 */
}

/* 입고 = 입고 자리로 MO → 'R' (W 500 으로 올라가기는 Motor_Run 규칙 ③) */
int MI(int channel, uint8_t x_id, uint8_t y_id, uint8_t t_id, int y, int lift_speed, int tilt_speed, int delay, int return_delay, int tilt_angle)
{
    if (dual_roder[channel].now_doing == 'W' || dual_roder[channel].now_doing == 'R') return 1;   /* 0. 이미 입고 (W 500 · 20) = 바로 완료 */
    dual_roder[channel].now_doing = CMD_MI;                         /*    움직이는 중 (렉 번호는 그대로 = 지금 있는 렉) */
    MO(channel, x_id, y_id, t_id, save.fp.in_x, y, lift_speed, tilt_speed, delay, return_delay, tilt_angle);   /* 1. 입고 20 으로 (막히면 그 자리 · 제자리 20 에서 기다림) */
    dual_roder[channel].now_doing = 'R';                            /* 2. 입고 대기 */
    return Motor_Stop() == 0;
}

/* 분배 = 렉으로 MO + 쏟기 */
int PO(int channel, uint8_t x_id, uint8_t y_id, uint8_t t_id, int rack, int x, int y, int dan, int lift_speed, int tilt_speed,
       int delay, int return_delay, int tilt_angle, int tilt_check)
{
    //int dir = 1;                                                    /* 기울 방향 [방향] A 홀수 렉 + · 짝수 − / B 반대 (틀리면 아래 두 줄만, 12/14) */
    //if (channel == 1 && rack % 2 == 0) dir = -1;                  /* [틸트시험] 틸트 켤 때 dir 세 줄 같이 풀기 (12/22) */
    //if (channel == 2 && rack % 2 == 1) dir = -1;

    MO(channel, x_id, y_id, t_id, x, y, lift_speed, tilt_speed, delay, return_delay, tilt_angle);   /* 1. 렉으로 : 단 높이 (12/16 사용자 : 단 도착 → FP 7 만큼 위 → 쏟기 → 단으로 복귀) */
                                                                    /* 2. 내 쪽 기둥 (위아래 전부) 은 Make_4_way 가 길을 고를 때 이미 봄 (12/17 tilt_wait 지움) */
    manjae_stop(channel, rack, dan);                                /*    규칙 1 : 가기 전부터 만재인 칸 → 안 쏟고 그 칸 앞에서 이 로더만 멈춤 (event.c, 12/24) */
    manjae_wait(channel);                                           /*    치우고 HMI 시작 → 이어서 쏟기 */
    dual_roder[channel].now_doing = 'T';                            /* 3. 쏟는 중 */
    while (Check_Safe_Wall(channel, x, y_mm(channel), x, y + save.fp.tilting_y) == 0 && Motor_Stop() == 0) osDelay(20);   /* 4. 올라갈 FP 7 이 방어벽 밖일 때까지 (보통 바로) */
    A_06(y_move(y_id, Y_MM(y + save.fp.tilting_y), lift_speed));    /*    단 + FP 7 tilting_y (30) 로 올림 */
    A_06(AM_Arrive(y_id, Y_MM(y + save.fp.tilting_y)));
    //A_07(TM_Move(t_id, dir * tilt_angle, tilt_speed));           /* 5. 렉 쪽으로 기울임 (PC 각도 · 속도 %)   [틸트시험] 12/14 Y 올림 · 복귀만 먼저 봄 → 주석 풀면 틸트 */
    //A_07(TM_Arrive(t_id, tilt_angle));                            /*    (TM_Arrive 는 각도 크기만 봄) */
    osDelay(return_delay * 10);                                     /* 6. 기울인 채 (PC 값 × 10ms) */
    //A_07(TM_C(t_id, tilt_speed));                                 /* 7. 틸트 가운데 (도착까지)   [틸트시험] */
    A_06(y_move(y_id, Y_MM(y), lift_speed));                        /* 8. 단 높이로 내림 */
    A_06(AM_Arrive(y_id, Y_MM(y)));
    manjae_stop(channel, rack, dan);                                /*    규칙 1 : 틸트 복귀 · Y 목표값 뒤에도 만재 → 이 로더만 멈춤 걸기 (쏟았으니 EO 는 보냄 → 서는 곳은 Motor_Run 끝) */
    dual_roder[channel].wait_start = osKernelGetTickCount();        /* 9. 쏟기 끝난 시각 = MI 기다리기 시작 (Motor_Request 규칙 12 : 먼저 끝난 로더가 먼저 MI. 'O' 보다 먼저 적음) */
    dual_roder[channel].now_doing = 'O';                            /*    쏟기 끝 */
    return Motor_Stop() == 0;
}

/* 원점 (켤 때 · 시작 · PC I, 11/29 사용자 구조) : 틸트 (벽 밀기) → 겹침이면 safe_x 만큼 떼기 → Y 원점 → W 500 · 20 → X 원점. 성공 1 / 실패 0
   주소 : A-Y 1 · B-Y 4 · A-X 3 · B-X 6 · 틸트 2 · 5 / X + = x2 쪽 (먼 벽) · − = 입고대 쪽 */
int I(void)
{
    int a_y = 0, b_y = 0;                                   /* FRAM Y 높이 mm (A · B) */
    int a_x = 0, b_x = 0;                                   /* FRAM X 위치 mm (A · B) */
    uint8_t x_id = 0;                                       /* 비켜 줄 X 주소 (3 · 6, 0 = 안 비킴) */
    int apart_mm = save.fp.safe_x;                          /* 비킬 거리 mm (방어벽 safe_x, + 먼 벽 쪽) */
    int32_t x_target;                                       /* 비킬 자리 펄스 (지금 칠판 + apart_mm) */
    int high = save.fp.in_y[1];                             /* 입고 높이 mm (W 500) : Y 원점 먼저 끝난 로더 */
    int low  = save.fp.in_y[2];                             /* 입고 대기 높이 mm (20) : 나중 로더 */
    uint32_t start;                                        /* 원점 시작 시각 (60초 제한) */

    /* 0. PC 설정 없음 (FP 1_2 입고 · FP 13 방어벽 = 0) → 안 함 (방어벽 0 이면 늘 "떨어짐" 으로 보여 부딪힘) */
    if (high == 0 || save.fp.safe_x == 0 || save.fp.safe_y == 0) {
        Log_Debug(LOG_FP_EMPTY);
        return 0;
    }

    /* 0-2. 틸트 원점 : 나중에 (TL57 원점 센서 생기면 여기, 11/30 7z RunTest 순서) */

    /* 1. FRAM 으로 누가 비킬지 (위에서 먼저 맞는 하나) */
    if (FRAM_YRead(&a_y, &b_y) == 0 || FRAM_XRead(&a_x, &b_x) == 0) {
        Log_Debug(LOG_FY_UNKNOWN);                          /* FRAM 없음 · 깨짐 → 떨어져 있다고 봄 → 안 비킴 */
    }
    else if (abs(a_x - b_x) < save.fp.safe_x && a_x >= X_MORE_3000 && b_x >= X_MORE_3000) {
        x_id = 3;                                           /* 겹침 · 둘 다 먼 벽 근처 → X 작은 쪽이 원점 쪽 (−) 으로 safe_x */
        if (b_x < a_x) x_id = 6;
        apart_mm = -apart_mm;
    }
    else if (abs(a_x - b_x) < save.fp.safe_x) {
        x_id = 3;                                           /* 겹침 → X 큰 쪽이 먼 벽 쪽 (+) 으로 safe_x */
        if (b_x > a_x) x_id = 6;
    }

    /* 2. safe_x 만큼 떼기 (X 원점 전이라 "지금 칠판 + mm") */
    if (x_id) {
        osDelay(2 * MOTOR_MS);      /* 칠판이 새로 적힌 뒤 목표를 계산 */
        x_target = A_X.pos + X_MM(apart_mm);                /* A_X (3) 지금 + 비킬 거리 */
        if (x_id == 6) x_target = B_X.pos + X_MM(apart_mm); /* B_X (6) */
        x_move(x_id, x_target, Y_UP_PERCENT);
        if (AM_Arrive(x_id, x_target) == 0) return 0;
    }

    /* 3. Y 둘 같이 원점 → 먼저 끝난 로더 = 'W' (입고 W 500) · 나중 = 'R' (입고 대기 20)
         끝난 대는 다시 안 물음 (else if : 한 바퀴에 하나만). 못 끝내면 0 → motor_basic_init 이 알람 10 (6대 멈춤) */
    dual_roder[1].now_doing = 'R';
    dual_roder[2].now_doing = 'R';
    y_home(1);
    y_home(4);
    start = osKernelGetTickCount();
    while (dual_roder[1].now_doing == 'R' && dual_roder[2].now_doing == 'R'
           && osKernelGetTickCount() - start < AM_HOME_TIMEOUT_MS && Motor_Stop() == 0) {
        if (home_end(1)) dual_roder[1].now_doing = 'W';
        else if (home_end(4)) dual_roder[2].now_doing = 'W';
        osDelay(ARRIVE_MS);
    }
    while (dual_roder[1].now_doing == 'W' && home_end(4) == 0
           && osKernelGetTickCount() - start < AM_HOME_TIMEOUT_MS && Motor_Stop() == 0) osDelay(ARRIVE_MS);   /* A 먼저 → B 기다림 */
    while (dual_roder[2].now_doing == 'W' && home_end(1) == 0
           && osKernelGetTickCount() - start < AM_HOME_TIMEOUT_MS && Motor_Stop() == 0) osDelay(ARRIVE_MS);   /* B 먼저 → A 기다림 */
    if (osKernelGetTickCount() - start >= AM_HOME_TIMEOUT_MS || Motor_Stop()) return 0;   /* 못 끝냄 · 알람 → 알람 10 */

    /* 4. 'W' 로더 → 입고 W 500 · 다른 로더 → 입고 대기 20 (같이 출발 → 둘 다 도착) */
    if (dual_roder[1].now_doing == 'W') {
        y_move(1, Y_MM(high), Y_UP_PERCENT);
        y_move(4, Y_MM(low),  Y_UP_PERCENT);
        if (AM_Arrive(1, Y_MM(high)) == 0 || AM_Arrive(4, Y_MM(low)) == 0) return 0;
    }
    if (dual_roder[2].now_doing == 'W') {
        y_move(4, Y_MM(high), Y_UP_PERCENT);
        y_move(1, Y_MM(low),  Y_UP_PERCENT);
        if (AM_Arrive(4, Y_MM(high)) == 0 || AM_Arrive(1, Y_MM(low)) == 0) return 0;
    }
    dual_roder[1].dan = 0;
    dual_roder[2].dan = 0;

    /* 5. X 둘 같이 원점 (높이 W 500 − 20 = 480 차이 > safe_y 340 이라 엇갈려도 됨). 6 이 먼저 끝나도 3 을 기다린 뒤 처음 물을 때 바로 끝 */
    x_home(3);
    x_home(6);
    start = osKernelGetTickCount();
    while (home_end(3) == 0 && osKernelGetTickCount() - start < AM_HOME_TIMEOUT_MS && Motor_Stop() == 0) osDelay(ARRIVE_MS);
    while (home_end(6) == 0 && osKernelGetTickCount() - start < AM_HOME_TIMEOUT_MS && Motor_Stop() == 0) osDelay(ARRIVE_MS);
    if (osKernelGetTickCount() - start >= AM_HOME_TIMEOUT_MS || Motor_Stop()) return 0;   /* 시간 넘음 · 알람 */
    osDelay(2 * MOTOR_MS);                                  /* 칠판이 새 0 으로 다시 적힐 때까지 (옛 X 를 보고 20 로더가 올라가지 않게, 12/25) */

    /* 6. 찜 처음 : 둘 다 서 있음 (moving 0 = 칠판 자리만 봄) */
    for (int n = 1; n <= 2; n++) {
        dual_roder[n].moving = 0;
        dual_roder[n].way_now = 0;
        dual_roder[n].way_n = 0;
        dual_roder[n].rack = 0;
        dual_roder[n].col = 0;
    }
    return 1;
}

/* (Comm_Task) 칠판 한 바퀴 (MOTOR_MS) 마다 두 로더 Y 높이 · X 위치를 FRAM 에 적음 → 끄고 켜도 기억 (11/26 · 27)
   두 대 다 진짜 위치일 때만 (칠판 known, a_motor.c) : 하나라도 모르면 그 쌍은 안 적음 (모르는 값으로 덮어쓰지 않게)
   FRAM 은 Comm_Task 만 씀 (설정 저장과 같은 태스크 = 잠금 필요 없음). 칠판은 보기만 */
void REG_FRAM(void)
{
    static uint32_t last = 0;                               /* 마지막으로 적은 시각 */

    if (state.now == 'H') return;                           /* 원점 중 : Motor_Task 의 I() · AM_Init 이 FRAM 을 읽음 → SPI 겹치지 않게 안 적음 (11/27) */
    if (osKernelGetTickCount() - last < MOTOR_MS) return;   /* 칠판 한 바퀴 안 지남 */
    last = osKernelGetTickCount();
    if (A_Y.known && B_Y.known) yFRAM(A_Y.pos / 10, B_Y.pos / 10);   /* Y : A · B 높이 (펄스 → mm) */
    if (A_X.known && B_X.known) xFRAM(A_X.pos / 10, B_X.pos / 10);   /* X : A · B 위치 */
}

/* 긴급정지 : 6대 모두 멈춤. 하나가 통신 실패해도 나머지는 꼭 보냄 (멈추기 = 따로 다 보내고 결과만 합침) */
int E_S (void)
{
    int ok = 1;            /* 1 = 다 멈춤 보냄 */

    for (uint8_t id = 1; id <= Dual_ID; id++) {  /* 나중에 방송 ID 0 한 번으로 */
        if (id == 2 || id == 5) {                /* 틸트 = TL57 (12/02) */
            //if (TM_Stop(id) == 0) ok = 0;      /* [틸트끔] 틸트를 움직이는 곳이 없음. 대답 없는 틸트를 기다리느라 X 멈춤이 늦어지지 않게 */
            continue;
        }
        if (AM_Stop(id) == 0) ok = 0;
    }
    return ok;             /* 하나라도 실패면 0 */
}

/* ======================= 모터 문 : 주문 큐 MoveQueue (A) · MoveQueueB (B) (ioc, 2칸, 12/03) → Motor_Task · Motor_B_Task =======================
   태스크는 주문을 "보기만" 하고 실행 → 끝나면 꺼냄. 그래서 큐 첫 칸 = 그 로더가 하는 중인 일 / 둘째 칸 = 끝나면 이어서 할 일 (MI 중 받은 PO) */

/* 로더 channel 의 주문 큐 (A MoveQueue · B MoveQueueB) */
static osMessageQueueId_t loader_q(int channel)
{
    if (channel == 2) return MoveQueueBHandle;
    return MoveQueueHandle;
}

/* 주문 받기 (아무 태스크) : 기계 상태로 받을 수 있나 → 로더마다 점수 → 높은 로더 큐에 넣고 1 / 아니면 0 (= NAK)
   점수 : 아래 줄일수록 높음 · 0 = 못 받음 · 둘이 같으면 A (12/24 : A 줄 · B 줄 따로 적던 것을 한 번씩만)
   MO · PO 점수가 둘 다 0 (두 로더 다 렉으로 가는 중 · 쏟는 중) = NAK : 입고에 짐 실을 로더가 없음 (12/04) */
int Motor_Request(MOVE flag)
{
    int move = (flag.cmd == CMD_MI || flag.cmd == CMD_MO || flag.cmd == CMD_PO);   /* 1 = 움직이는 명령 (0 = 원점) */
    int ok = 0;                                                         /* 1 = 지금 기계 상태에서 받을 수 있음 */
    int c;                                                              /* 로더 번호 (1 A · 2 B) */
    int doing;                                                          /* 그 로더가 지금 하는 일 */
    int orders;                                                         /* 그 로더 큐에 든 주문 수 (0 = 놂 · 1 = 일 하나 · 2 = 꽉 참) */
    int score;                                                          /* 그 로더 점수 */
    int best = 0;                                                       /* 제일 높은 점수 */
    int channel = 0;                                                    /* 받을 로더 (0 = 없음) */
    int put = 0;                                                        /* 1 = 큐에 넣음 */

    /* ━━ 1. 기계 상태 ('H' 'M' 'E' 'A' 는 못 받음) ━━ */
    if (state.now == 'W') ok = 1;                                       /* 대기 : 다 받음 */
    if (state.now == 'I' && move == 0) ok = 1;                          /* 초기상태 : 원점만 */
    if ((state.now == 'R' || state.now == 'S') && move) ok = 1;         /* 운전 · 멈춤 : MI · MO · PO 만 (멈춤이면 큐에 받아만 두고 시작 누르면 함, 12/24) */
    if (ok == 0) return 0;

    osKernelLock();                                                     /* 보기 → 고르기 → 넣기 사이에 로더 태스크가 못 끼어듦 (12/09) */
    if (move == 0) channel = 1;                                         /* 원점 : A 태스크가 두 로더 다 */

    /* ━━ 2. 로더마다 점수 ━━ */
    for (c = 1; c <= 2; c++) {
        doing = dual_roder[c].now_doing;
        orders = osMessageQueueGetCount(loader_q(c));
        if (dual_roder[c].pause) orders = 2;                            /* 규칙 1 : 만재로 멈춘 로더 = 꽉 찬 것처럼 → 명령은 다른 로더로 */
        score = 0;

        if (flag.cmd == CMD_MI) {
            if (doing == CMD_MO && orders == 0) score = 1;              /* 20 → W 500 올라가는 중 → 다 올라가면 바로 완료 */
            if (doing == 'W' || doing == 'R') score = 2;                /* 입고에 서 있음 → 바로 완료 */
            if ((doing == 'W' || doing == 'R') && orders == 1) score = 3;                         /* PO 를 받아 두고 아직 안 나감 (멈춤 중) → 쏟고 와서 MI */
            if ((doing == CMD_PO || doing == CMD_MO || doing == 'T') && orders == 1) score = 4;   /* 규칙 4 : 렉 가는 중 · 쏟는 중 → EO 뒤 바로 MI */
            if (doing == 'O' && orders == 0) score = 5;                 /* 규칙 13 : 쏟기 끝난 로더 먼저 */
        }
        else if (move) {                                                /* MO · PO */
            if ((doing == CMD_MI || doing == 'O') && orders == 1) score = 1;   /* MI 하는 중 · MI 받아 둠 → MI 끝나고 이어서 */
            if (doing == 'R' && orders == 0) score = 2;                 /* 입고 20 */
            if (doing == CMD_MO && orders == 0) score = 3;              /* 20 → W 500 올라가는 중 */
            if (doing == 'W' && orders == 0) score = 4;                 /* 입고 W 500 */
        }

        if (score > best) { best = score;  channel = c; }
    }
    if (flag.cmd == CMD_MI && best == 5 && score == 5 && dual_roder[2].wait_start < dual_roder[1].wait_start) channel = 2;   /* 규칙 12 : 둘 다 쏟기 끝 → 먼저 끝난 로더 */

    /* ━━ 3. 그 로더 큐에 넣기 ━━ */
    if (channel) put = (osMessageQueuePut(loader_q(channel), &flag, 0, 0) == osOK);
    osKernelUnlock();
    return put;                                                         /* 0 = 받을 로더 없음 · 큐 꽉 참 (NAK) */
}

/* 동작 끝 : 성공이면 완료응답 AI · AO · EO (cmd.c 가 보내고 W 도 cmd.c) + 완료 로그 (걸린 시간) */
static void move_done(MOVE flag, uint32_t start, int ok)
{
    char done[24];
    char head = 'A';                                                    /* 완료응답 첫 글자 : AI · AO = 'A' / EO = 'E' */
    const char *result = "FAIL";                                        /* 로그 글자 */

    if (flag.cmd == CMD_PO) head = 'E';
    if (ok) {
        result = "Complete";
        snprintf(done, sizeof(done), "%c%c_%d_%d_%d", head, flag.cmd & 0xFF, flag.rack, flag.col, flag.dan);
        Done_Send(done);                                                /* AI_1_1_2 / AO_1_3_2 / EO_1_3_2 */
    }
    Log_Debug(LOG_MOVE_DONE, flag.cmd >> 8, flag.cmd & 0xFF, flag.rack, flag.col, flag.dan,
              result, (unsigned long)(osKernelGetTickCount() - start));
}

/* 로더 channel 태스크 한 바퀴 (A Motor_Task = Motor_Run(1) · B Motor_B_Task = Motor_Run(2), 따로 동시에)
   1. 주문 보기 (없으면 20 → W) → 2. 렉 칸 mm → 3. 명령마다 한 줄 → 꺼냄 (12/17 사용자 : 줄이기) */
void Motor_Run(int channel)
{
    MOVE flag;                                                         /* 주문서 */
    uint32_t start;                                                    /* 시작 시각 (완료 로그) */
    int x, y, col;                                                     /* 렉 칸 X · Y mm · X 표 칸 번호 (flag.col 은 완료응답에 그대로) */
    uint8_t x_id = 3, y_id = 1, t_id = 2;                              /* A : X 3 · Y 1 · 틸트 2 */

    if (channel == 2) { x_id = 6;  y_id = 4;  t_id = 5; }              /* B : X 6 · Y 4 · 틸트 5 */

    /* ━━ 1. 주문 보기 (10ms, 보기만 = 큐에 남음 = 동작 중)
          없음 : 20 로더는 W 500 으로 (규칙 ③). 가도 되나는 Check_Safe_Wall (Make_4_way 길 1), 막히면 다음 바퀴 (주문이 있으면 MO · PO 가 길 1 로 먼저 올라감)
          멈춤 'S' : 주문을 시작 안 함 (큐에 그대로 → 시작 누르면 함). 20 로더는 W 까지만 올라와서 섬 (12/24, 전엔 태스크 맨 앞 Pause_Wait) ━━ */
    if (state.now == 'S') osDelay(20);                                 /*    멈춤 중엔 큐를 안 보니 여기서 잠 */
    if (state.now == 'S' || xQueuePeek((QueueHandle_t)loader_q(channel), &flag, pdMS_TO_TICKS(10)) == pdFALSE) {
        if (dual_roder[channel].now_doing == 'R' && (state.now == 'W' || state.now == 'R' || state.now == 'S')) {
            osKernelLock();                                            /*    보기 → 찜 한 번에 */
            dual_roder[channel].way_n = Make_4_way(channel);
            if (dual_roder[channel].way_n == 0) { osKernelUnlock();  return; }
            dual_roder[channel].now_doing = CMD_MO;                    /*    올라가는 중 */
            Move_by_way(channel, x_id, y_id, Y_UP_PERCENT);            /*    찜 · 잠금 풂 · 출발 · 도착 */
            dual_roder[channel].now_doing = 'W';
            if (Motor_Stop()) dual_roder[channel].now_doing = 'R';     /*    알람 · 긴급정지 = 'R' 그대로 */
        }
        return;
    }
    start = osKernelGetTickCount();

    /* ━━ 2. 렉 칸 → X · Y mm (FP 3 · 5 표) : 짝수 렉 = 왼쪽 표 · 홀수 렉 = 오른쪽 표 / 3 · 4렉 = X 표 5 ~ 8 칸 (4열 x5 … 1열 x8) ━━ */
    col = flag.col;
    if (flag.rack >= 3 && flag.col >= 1 && flag.col <= 4) col = 9 - flag.col;
    x = save.fp.left_x[col];   y = save.fp.left_y[flag.dan];
    if (flag.rack % 2 == 1) { x = save.fp.right_x[col];  y = save.fp.right_y[flag.dan]; }

    /* ━━ 3. 명령마다 한 줄. MO · PO 는 움직이는 중 · 갈 렉을 받자마자 적음 (상대가 기둥을 미리 봄). MI 는 MI 안에서 ━━ */
    if (flag.cmd == CMD_MO || flag.cmd == CMD_PO) {
        dual_roder[channel].now_doing = flag.cmd;
        dual_roder[channel].rack = flag.rack;
    }
    switch (flag.cmd) {
    case CMD_I:  motor_basic_init();  break;                           /* 원점 (A 만) */
    case CMD_MI: move_done(flag, start, MI(channel, x_id, y_id, t_id, save.fp.in_y[2], flag.lift_speed, flag.tilt_speed, flag.delay, flag.return_delay, flag.tilt_angle));  break;
    case CMD_MO: move_done(flag, start, MO(channel, x_id, y_id, t_id, x, y, flag.lift_speed, flag.tilt_speed, flag.delay, flag.return_delay, flag.tilt_angle));  break;
    case CMD_PO: move_done(flag, start, PO(channel, x_id, y_id, t_id, flag.rack, x, y, flag.dan, flag.lift_speed, flag.tilt_speed,
                                           flag.delay, flag.return_delay, flag.tilt_angle, flag.tilt_check));  break;
    }

    manjae_wait(channel);                                              /* 규칙 1 : PO 가 만재로 멈춤을 걸었으면 풀릴 때까지 여기서 섬 (EO 는 위에서 이미 보냄, 12/24) */
    osMessageQueueGet(loader_q(channel), &flag, NULL, 0);              /* 끝 → 꺼냄 (큐 빔 = 다음 주문 받음) */
}

/* 그 로더가 하던 PO 의 칸이 아직 만재면 1 (event.c btn_run 이 풀기 전에 물음 → 치우고 시작, 억지로는 PC D_렉). 12/24 : 로더마다 따로 (po_full 과 합침)
   지금 주문서는 큐에 남아 있으니 꺼내지 않고 보기만 (xQueuePeek, 0 = 안 기다림) */
int PO_manjae(int channel)
{
    MOVE flag;

    return xQueuePeek((QueueHandle_t)loader_q(channel), &flag, 0) == pdTRUE && flag.cmd == CMD_PO && manjae_on(flag.rack, flag.dan);
}

/* 규칙 1 (12/24) 정지선 : 만재로 멈춤 (pause) 이 걸려 있으면 풀릴 때까지 여기 서 있음 (안 걸렸으면 바로 지나감). 멈춤 대기라 시간 제한 없음, 긴급정지 · 알람이면 빠짐
   걸기 = event.c manjae_stop / 풀기 = HMI 시작 (치운 뒤) · PC D_렉
   받아 둔 MI (큐 둘째 칸) 는 다른 로더로 넘김 : 여기 묶이면 AI 가 안 가서 PC 가 다른 로더도 못 씀. 넘길 로더가 없으면 도로 넣고 다음 바퀴에 다시 */
static void manjae_wait(int channel)
{
    MOVE po, mi;                                                       /* 큐 첫 칸 (지금 PO) · 둘째 칸 (받아 둔 MI) */

    while (dual_roder[channel].pause && Motor_Stop() == 0) {
        if (osMessageQueueGetCount(loader_q(channel)) == 2) {
            osKernelLock();                                            /*    둘째 칸만 꺼내기 = 둘 다 꺼냈다가 PO 만 도로 (한 번에) */
            osMessageQueueGet(loader_q(channel), &po, NULL, 0);
            osMessageQueueGet(loader_q(channel), &mi, NULL, 0);
            osMessageQueuePut(loader_q(channel), &po, 0, 0);
            osKernelUnlock();
            if (Motor_Request(mi) == 0) osMessageQueuePut(loader_q(channel), &mi, 0, 0);
        }
        osDelay(20);
    }
}
