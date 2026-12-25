/*
 * fram.c : FRAM 칩 읽기 · 쓰기만 (SPI1). 무엇을 어디에 둘지는 save.h 의 FRAM 지도 (HEAD · FS · FP · FI _ADDR)
 *
 *   FRAM_Write(주소, 칸, 크기) : 주소부터 크기만큼 쓰기
 *   FRAM_Read (주소, 칸, 크기) : 주소부터 크기만큼 읽기
 *
 *   yFRAM(A, B) · xFRAM(A, B) · FRAM_YRead(&A, &B) · FRAM_XRead(&A, &B) : 로더 Y 높이 · X 위치 (FY · FX_ADDR, 11/27) — 켤 때 겹쳐 있나
 *
 *   명령 = [명령 1바이트][주소 2바이트][데이터 …]  (주소 2바이트 = 최대 64KB 칩)
 *   FRAM 은 지우기 없이 바로 써지고, 거의 무한히 다시 써도 됨
 */
#include "fram.h"
#include "save.h"           /* FRAM 지도 (FY_ADDR) */
#include "spi.h"
#include "cmsis_os2.h"

#define WREN   0x06     /* 쓰기 허용 */
#define WRITE  0x02     /* 쓰기 */
#define READ   0x03     /* 읽기 */

#define POS_CHECK   0x0425      /* FY · FX 덩어리 표시 (save.c SAVE_MAGIC 과 같은 숫자) : 이게 있어야 값을 믿음 */

/* FY · FX 덩어리 (FRAM 에 이 모양 그대로, 11/27 : Y · X 같은 모양) */
typedef struct
{
    uint16_t check;     /* POS_CHECK 이면 아래 값을 믿음 (한 번도 안 적은 FRAM = 아무 값) */
    int32_t  a;         /* A 로더 mm */
    int32_t  b;         /* B 로더 mm */
} AB_POS;

/* 칩 선택 (NSS) : 1 = 선택(Low), 0 = 해제(High) */
static void chip(int on)
{
    if (on) {
        __HAL_SPI_ENABLE(&hspi1);
    }
    else {
        __HAL_SPI_DISABLE(&hspi1);
        osDelay(2);        /* 풀업으로 High 될 때까지 */
    }
}

/* addr 번지부터 data 를 size 바이트 쓰기. 성공 1 / 실패 0 */
int FRAM_Write(uint16_t addr, void *data, int size)
{
    uint8_t wren = WREN;
    uint8_t cmd[3] = { WRITE, addr >> 8, addr & 0xFF };     /* 쓰기 + 주소 (높은 바이트 먼저) */
    int ok;

    /* 1. 쓰기 허용 : NSS 가 High 로 올라가야 적용됨 */
    chip(1);
    ok = HAL_SPI_Transmit(&hspi1, &wren, 1, 100) == HAL_OK;
    chip(0);
    if (ok == 0) return 0;

    /* 2. 명령 + 주소 → 데이터 */
    chip(1);
    ok = HAL_SPI_Transmit(&hspi1, cmd, 3, 100) == HAL_OK
      && HAL_SPI_Transmit(&hspi1, (uint8_t *)data, size, 100) == HAL_OK;
    chip(0);

    return ok;
}

/* addr 번지부터 size 바이트 읽어 data 에. 성공 1 / 실패 0 */
int FRAM_Read(uint16_t addr, void *data, int size)
{
    uint8_t cmd[3] = { READ, addr >> 8, addr & 0xFF };      /* 읽기 + 주소 */
    int ok;

    chip(1);
    ok = HAL_SPI_Transmit(&hspi1, cmd, 3, 100) == HAL_OK
      && HAL_SPI_Receive(&hspi1, (uint8_t *)data, size, 100) == HAL_OK;
    chip(0);

    return ok;
}

/* 두 로더 Y 높이 저장 (A · B 한 번에) : mm (원점 0 = 아래 벽 + 50mm, 위 = +). 성공 1 / 실패 0 */
int yFRAM(int a_y, int b_y)
{
    AB_POS y = { POS_CHECK, a_y, b_y };                          /* 표시 + 두 값 */
    return FRAM_Write(FY_ADDR, &y, sizeof(y));
}

/* 두 로더 X 위치 저장 (A · B 한 번에) : mm (원점 0 = 입고대 벽 + 50mm, x2 쪽 = +). 성공 1 / 실패 0 */
int xFRAM(int a_x, int b_x)
{
    AB_POS x = { POS_CHECK, a_x, b_x };
    return FRAM_Write(FX_ADDR, &x, sizeof(x));
}

/* 두 틸트 벽 → 가운데 각도 저장 (A · B, 12/03 임시 : 원점 센서 없음) : 도. 성공 1 / 실패 0 */
int tFRAM(int a_t, int b_t)
{
    AB_POS t = { POS_CHECK, a_t, b_t };
    return FRAM_Write(FT_ADDR, &t, sizeof(t));
}

/* 로더 위치 지우기 (CLI FRAMCLR, 11/27) : Y · X · 틸트 덩어리 표시를 0 으로 → 다음 HOME 은 "모름". FS · FP 설정은 그대로. 성공 1 / 실패 0
   틸트 모름 = 다음 HOME 때 그 자리를 가운데로 보고 벽 각도를 다시 적음 (켜기 전 손으로 가운데) */
int clearFRAM(void)
{
    AB_POS none = { 0, 0, 0 };                                   /* 표시 0 = 모름 */
    return FRAM_Write(FY_ADDR, &none, sizeof(none))
        && FRAM_Write(FX_ADDR, &none, sizeof(none))
        && FRAM_Write(FT_ADDR, &none, sizeof(none));
}

/* 켤 때 두 로더 Y 높이 읽기 → *a_y · *b_y. 적힌 적 있으면 1 / 모름 0 (그때 값은 안 믿음) */
int FRAM_YRead(int *a_y, int *b_y)
{
    AB_POS y;

    if (FRAM_Read(FY_ADDR, &y, sizeof(y)) == 0) return 0;       /* 읽기 실패 = 모름 */
    *a_y = y.a;
    *b_y = y.b;
    return y.check == POS_CHECK;                                 /* 표시 있음 = 적힌 적 있음 */
}

/* 켤 때 두 로더 X 위치 읽기 → *a_x · *b_x. 적힌 적 있으면 1 / 모름 0 */
int FRAM_XRead(int *a_x, int *b_x)
{
    AB_POS x;

    if (FRAM_Read(FX_ADDR, &x, sizeof(x)) == 0) return 0;
    *a_x = x.a;
    *b_x = x.b;
    return x.check == POS_CHECK;
}

/* 켤 때 두 틸트 벽 → 가운데 각도 읽기 → *a_t · *b_t. 적힌 적 있으면 1 / 모름 0 */
int FRAM_TRead(int *a_t, int *b_t)
{
    AB_POS t;

    if (FRAM_Read(FT_ADDR, &t, sizeof(t)) == 0) return 0;
    *a_t = t.a;
    *b_t = t.b;
    return t.check == POS_CHECK;
}
