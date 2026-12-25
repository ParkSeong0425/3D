/*
 * save.h
 *
 *  Created on: Sep 15, 2026
 *      Author: HWNOT
 */
#ifndef INC_SAVE_H_
#define INC_SAVE_H_

#include "main.h"

/* FRAM 지도 : 덩어리마다 시작 주소를 정해 둠 → 한 덩어리에 칸을 늘려도 다른 덩어리는 안 밀림
   (칸을 늘릴 때는 다음 덩어리 주소를 넘지 않는지만 확인. 새 덩어리는 FI 뒤에 새 주소로) */
#define HEAD_ADDR   0x0001      /* magic 2 + version 2 = 4B */
#define VER_ADDR    0x0003
#define FS_ADDR     0x0010      /* 장비 / 위치 개수   9B  (~0x00FF 까지 여유) */
#define FP_ADDR     0x0200      /* 위치 설정        272B  (~0x03FF 까지 여유. 11/11 : 표 1 번 칸부터 → SAVE_VERSION 10) */
#define FI_ADDR     0x0030      /* 네트워크          24B  (11/11 : 0x1000 → 0x0400. 칩이 4KB 면 0x1000 = 0x0000 으로 돌아가 HEAD · FS 와 겹쳐 깨짐) */
#define FY_ADDR     0x0100      /* 로더 Y 높이       12B  (11/25 : 켤 때 누가 위인지. fram.c yFRAM · FRAM_YRead) */
#define FX_ADDR     0x0110      /* 로더 X 위치       12B  (11/27 : 켤 때 X 로 떨어져 있나. fram.c xFRAM · FRAM_XRead) */
#define FT_ADDR     0x0120      /* 틸트 벽 → 가운데  12B  (~0x01FF 여유. 12/03 임시 : 원점 센서 없음. fram.c tFRAM · FRAM_TRead) */
#define FD_ADDR     0x0130      /* 만재 포트 설정     8B  (12/23 : 쓰는 포트 · 극성. manjae.c Manjae_Set · Manjae_Load) */

/* 장비 / 위치 개수 */
typedef struct
{
    uint8_t rack;             /* 1 고정 */
    char type;                /* S / I */
    uint8_t rack_channel;     /* 렉 개수 1~4 (홀수 렉 = 오른쪽, 짝수 렉 = 왼쪽) */

    uint8_t in_x;             /* 1 고정 */
    uint8_t in_y;             /* 1~5 */

    uint8_t left_x;           /* 1~9 */
    uint8_t left_y;           /* 1~9 */

    uint8_t right_x;          /* 1~9 */
    uint8_t right_y;          /* 1~9 */

    uint16_t option[5];           /* 10000~00001 */

} FS_Data;


/* 위치 설정 : 표는 1 번 칸부터 (열 · 단 번호 = 칸 번호, PC 가 말하는 번호 그대로). [0] 은 안 씀 */
typedef struct
{
    /* FP 1 : 입고 X */
    int32_t in_x;

    /* FP 2 : 입고 Y   ([1] = 1 단 … [5] = 5 단, [0] 안 씀) */
    int32_t in_y[6];

    /* FP 3 : Left X   ([1] = 1 열 … [9] = 9 열, [0] 안 씀) */
    int32_t left_x[10];

    /* FP 4 : Left Y   ([1] = 1 단 … [9] = 9 단) */
    int32_t left_y[10];

    /* FP 5 : Right X  ([1] = 1 열 … [9] = 9 열) */
    int32_t right_x[10];

    /* FP 6 : Right Y  ([1] = 1 단 … [9] = 9 단) */
    int32_t right_y[10];

    /* FP 7 : 리프트 / 틸팅 설정 */
    int32_t lift_y_offset;
    int32_t tilt_angle;
    int32_t tilting_y;
    int32_t tilting_y_speed;
    int32_t tilt_check_time;     /* 틸팅 검사시간 ms */

    /* FP 8 */
    int32_t y_offset;

    /* FP 9 */
    int32_t tilt_offset;

    /* FP 10 */
    int32_t x_offset;

    /* FP 11 */
    int32_t speed_x;
    int32_t speed_tilt;
    int32_t speed_y;

    /* FP 12 */
    int32_t accdec_x;
    int32_t accdec_tilt;
    int32_t accdec_y;

    /* FP 13 : 방어벽 (듀얼 11/27) : 두 로더가 서로 이 안으로 못 들어옴. FP_1_=_550_340 */
    int32_t safe_x;               /* X 양쪽 mm (550) */
    int32_t safe_y;               /* Y 위아래 mm (340) */


} FP_Data;


/* 네트워크 설정 */
typedef struct
{
    uint8_t ip[4];
    uint8_t sn[4];
    uint8_t gw[4];
    uint8_t dip[4];

    uint16_t port;
    uint8_t mode;
    uint32_t timeout;

} FI_Data;


/* 설정 전체 (RAM, 평소엔 이것만 봄) : 덩어리마다 FRAM 지도 주소에 따로 저장 */
typedef struct
{
    uint16_t magic;
    uint16_t version;

    FS_Data fs;
    FP_Data fp;
    FI_Data fi;

} SAVE_Data;

extern SAVE_Data save;

int Save_Init(void);
int FS(int rack, char type, int rack_channel,
       int in_x, int in_y,
       int left_x, int left_y,
       int right_x, int right_y,int option);
int FP(int rack, char no, int value[]);   /* no = 항목 글자 '1' ~ '9', ':' 10 ';' 11 '<' 12 '=' 13 (프로토콜 그대로) */
int FI(int no, int value[]);
int FD(void);
int X_Reset(void);                  /* X 엔코더 리셋 (PC 01x) : 두 X 바퀴 수 0 → 원점을 다시 잡아야 움직임 */

int Setting_Default_PIMZ(void);     /* 거래처 PIMZ 기본 설정 : FS + FP 한 번에 저장 (PC ALL_PIMZ) */

#endif
