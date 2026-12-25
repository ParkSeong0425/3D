/*
 * t_motor.c : 틸트 TL57-R (듀얼 12/02 : 두 대, id = 드라이브 주소 2 A 틸트 · 5 B 틸트)
 *
 *  주소 · 속도 = 드라이브 딥 스위치 (SW1 ~ 4 주소, SW5 OFF = 115200). 32비트는 위 칸 먼저
 *  칠판 = A_TILT · B_TILT (a_motor.c, Bus_Task TM_Read 가 MOTOR_MS 마다 적음, 위치 = 도)
 *
 *  Created on: Sep 11, 2026
 *      Author: HWNOT
 */
#include "t_motor.h"
#include "a_motor.h"       /* 칠판 A_TILT · B_TILT */
#include "usart.h"
#include "modbus.h"        /* MB_Read · MB_Write : 글 모양 (11/23) */
#include "flag.h"          /* BOARD_NEW : 칠판 새로 적음 초인종 */
#include "event.h"
#include "save.h"
#include "status.h"
#include "alarm.h"
#include "cmsis_os2.h"
#include <stdlib.h>

/* TL57-R 레지스터 (이름 = 매뉴얼 번호 PA_xxx, 12/02) */
#define PA_004        0x0004   /* 운전 상태 (TM_DONE · TM_HOMED …) */
#define PA_005        0x0005   /* 지금 알람 (5 = 위치 편차 : 벽에 막힘) */
#define PA_008        0x0008   /* 지금 위치 펄스 (32bit, PA_008 위 · PA_009 아래) */
#define PA_022       0x0022   /* 기본 방향 */
#define PA_023        0x0023   /* 1바퀴 펄스 */
#define PA_030        0x0030   /* JOG 속도 rpm (부호 = 방향) */
#define PA_031        0x0031   /* JOG 가속 ms */
#define PA_032        0x0032   /* JOG 감속 ms */
#define PA_033        0x0033   /* 시작 rpm */
#define PA_034        0x0034   /* 가속 */
#define PA_035        0x0035   /* 감속 */
#define PA_036        0x0036   /* 위치 이동 rpm */
#define PA_037        0x0037   /* 목표 위치 (32bit, PA_037 위 · PA_038 아래) */
#define PA_04E       0x004E   /* 제어 워드 (아래 GO_ABS · START_HOME · JOG · STOP) */
#define PA_04F        0x004F   /* 보조 제어 (아래 ENABLE · ALARM_CLEAR · ZERO_POS) */
#define PA_102        0x0102   /* 최대 전류 mA (벽 밀 때 약하게) */
#define PA_10A        0x010A   /* 위치 편차 알람 기준 */

#define GO_ABS        0x0007   /* PA_04E : 절대 이동 출발 */
#define JOG          0x0008   /* PA_04E Bit3 JOG */
#define STOP          0x0020   /* PA_04E Bit5 정지 (감속, 급정지는 Bit6) */
#define ZERO_POS      0x0400   /* PA_04F : 지금 자리 = 0 */
#define ENABLE        0x0500   /* PA_04F : 서보 켜기 */
#define ALARM_CLEAR   0x0300   /* PA_04F : 지금 알람 지우기 */

#define TM_MAP_COUNT  6        /* Bus_Task 한 번에 읽는 칸 : PA_004 상태 · 005 알람 · 006 · 007 · 008 위치 위 · 009 위치 아래 */


/* 한 칸 쓰기 (06) : 글 모양 · 다시 묻기 · 검사는 modbus.c */
static int write16(uint8_t id, uint16_t reg, uint16_t val)
{
    return MB_Write(id, reg, 1, &val, T_RX_MS);
}

/* 32비트 쓰기 (10) : 위 칸 먼저 (TL57) */
static int write32(uint8_t id, uint16_t reg, int32_t val)
{
    uint16_t data[2];

    data[0] = (uint16_t)((uint32_t)val >> 16);     /* 위 칸 */
    data[1] = (uint16_t)val;                        /* 아래 칸 */
    return MB_Write(id, reg, 2, data, T_RX_MS);
}

/* (디버그 · CLI) 틸트 레지스터 읽기 : qty 1 = 16bit · 2 = 32bit (위 칸 먼저). 읽으면 1 / 대답 없음 0 */
int TM_ReadReg(uint8_t id, uint16_t reg, uint16_t *out, uint8_t qty)
{
    return MB_Read(id, reg, qty, out, MOTOR_RETRY, T_RX_MS);
}

/* % → rpm : 100% = FP 11 틸트 속도 (0 이면 TM_MAX_RPM) */
static int speed_rpm(int percent)
{
    if (save.fp.speed_tilt == 0) return percent * TM_MAX_RPM / 100;    /* 안 정함 : 기본값 */
    return percent * save.fp.speed_tilt / 100;                         /* FP 11 */
}

/* 가감속 ms : FP 12 틸트 (0 이면 TM_ACC_MS) */
static int accdec_ms(void)
{
    if (save.fp.accdec_tilt == 0) return TM_ACC_MS;    /* 안 정함 : 기본값 */
    return save.fp.accdec_tilt;                        /* FP 12 */
}

/* 틸트가 deg(도) 에 도착 + 멈출 때까지 기다림 (최대 MOVE_MS, 각도는 크기로) : 도착 1 / 못 감 · 긴급정지 · 알람 0
   선에 묻지 않고 칠판 (A_TILT · B_TILT) 만 봄. 멈춤 = PA_004 Bit0 도착 + Bit2 안 움직임 */
int TM_Arrive(uint8_t id, int deg)
{
    uint32_t start = osKernelGetTickCount();
    int32_t pos;
    uint16_t run;

    for (;;) {
        pos = A_TILT.pos;  run = A_TILT.state;
        if (id == 5) { pos = B_TILT.pos;  run = B_TILT.state; }
        if (A_TILT.alarm && id == 2) return 0;                          /* 드라이브 알람 (5 = 막힘) : 30초 안 기다림 (12/08) */
        if (B_TILT.alarm && id == 5) return 0;
        if (abs(abs(pos) - deg) <= 2 && (run & TM_DONE) && (run & TM_RUN) == 0) return 1;   /* 2도 안 + 멈춤 */
        if (osKernelGetTickCount() - start > MOVE_MS) return 0;         /* MOVE_MS 넘음 */
        if (Motor_Stop()) return 0;                                     /* 긴급정지 · 알람 */
        osThreadFlagsWait(BOARD_NEW, osFlagsWaitAny, 2 * MOTOR_MS);   /* 칠판 새로 적힐 때까지 (Bus_Task 초인종) */
    }
}

/* 절대 각도 이동 (+ 바깥 : A 왼쪽 · B 오른쪽 / - 안쪽, 0 = 가운데). 긴급정지 · 알람이면 안 움직임 */
int TM_Move(uint8_t id, int32_t deg, int percent)
{
    if (Motor_Stop()) return 0;                             /* 문 2 : 긴급정지 · 알람이면 안 움직임 (status.c) */
    int rpm = speed_rpm(percent);
    int32_t pulse = deg * TM_PULSE * TM_GEAR / 360;         /* 32비트로 충분 (90도 × 20000 = 180만) */
    return write16(id, PA_034, accdec_ms())
        && write16(id, PA_035, accdec_ms())
        && write16(id, PA_036, rpm)
        && write32(id, PA_037, pulse)
        && write16(id, PA_04E, GO_ABS)
        && write16(id, PA_04E, 0);
}

/* 틸트 가운데 (0도) 로 → 도착까지. 도착 1 / 실패 0 (알람 07 은 부르는 쪽 run.c 가 붙임) */
int TM_C(uint8_t id, int percent)
{
    TM_Move(id, 0, percent);                                /* 가운데로 출발 */
    return TM_Arrive(id, 0);                                /* 도착 + 멈춤 */
}

int TM_Stop(uint8_t id) { return write16(id, PA_04E, STOP); }

/* 수동 JOG (PA_04E Bit3) : 속도 · 가감속 → JOG 켬. 멈춤은 TM_Stop (Bit5 감속 정지) */
int TM_Jog(uint8_t id, int dir, int percent)
{
    if (Motor_Stop()) return 0;                             /* 문 2 : 긴급정지 · 알람이면 안 움직임 */
    return write16(id, PA_030, dir * speed_rpm(percent))   /* + 왼쪽 / - 오른쪽 */
        && write16(id, PA_031, accdec_ms())
        && write16(id, PA_032, accdec_ms())
        && write16(id, PA_04E, JOG);
}

/* 알람 풀기 : 남은 이동 명령도 지움 (안 지우면 풀리자마자 옛 목표로 다시 밂). 과전류 · 과전압 · 저전압은 전원 껐다 켜야 함 */
int TM_AlarmReset(uint8_t id)
{
    int s = TM_Stop(id);                        /* 1. 남은 이동 멈춤 (PA_04E ← 0x0020) */
    int a = write16(id, PA_04F, ALARM_CLEAR);   /* 2. 알람 풀기 (PA_04F ← 0x0300) */
    int e = write16(id, PA_04F, ENABLE);        /* 3. 서보 켜기 (알람 뒤 꺼져 있을 수 있음, 7z RunTest, 12/03) */
    int z = write16(id, PA_04F, ZERO_POS);      /* 4. 지금 자리 = 0 : 쌓인 계획 위치 버림 */
    int c = write16(id, PA_04E, 0);             /* 5. 제어 칸 비우기 (다음 GO_ABS 가 새 명령으로 보이게) */
    return s && a && e && z && c;               /* 하나라도 실패면 0 */
}

/* 벽까지 밀기 (틸트 원점 · 쏟기, 12/03. 7z RunTest 순서, 원점 센서 생기면 원점은 센서로) : dir +1 / -1
   전류 약하게 → JOG 천천히 → 벽에 막혀 위치 편차 알람 (PA_005 = 5, 칠판) → 각도 읽기 → TM_AlarmReset (벽 = 0) → 전류 되돌림
   *deg = 0 잡기 전 벽 각도 (드라이브에 바로 물음 : 칠판은 한 바퀴 늦을 수 있어서). 부르는 쪽은 TM_Move(-deg) 로 되돌아옴
   percent = JOG 속도 % (원점 TM_PUSH_PERCENT · 쏟기 PC PO 의 틸트 속도, 12/04)
   닿음 1 / 시간 넘음 · 통신 실패 · 긴급정지 0 */
int TM_Wall(uint8_t id, int dir, int percent, int *deg)
{
    uint16_t ma = 0;                                        /* 원래 전류 mA */
    uint16_t code = 0;                                      /* 칠판 알람 (5 = 닿음) */
    uint16_t w[2] = {0};                                    /* 벽 위치 펄스 : 위 칸 · 아래 칸 */
    uint32_t start = osKernelGetTickCount();

    if (MB_Read(id, PA_102, 1, &ma, MOTOR_RETRY, T_RX_MS) == 0) return 0;   /* 1. 원래 전류 기억 */
    if (write16(id, PA_102, TM_PUSH_MA) == 0) return 0;                    /* 2. 약하게 */
    write16(id, PA_031, accdec_ms());                                       /* 3. JOG 가속 ms (FP 12, 0 이면 500) : 빠른 JOG 를 확 출발하면 가짜 벽 (12/07) */
    write16(id, PA_032, accdec_ms());                                       /*    JOG 감속 ms */
    write16(id, PA_030, dir * speed_rpm(percent));                          /*    dir 쪽으로 JOG (속도 %) */
    write16(id, PA_04E, JOG);
    while (code == 0 && osKernelGetTickCount() - start < TM_WALL_MS && Motor_Stop() == 0) {   /* 4. 벽 닿을 때까지 */
        osThreadFlagsWait(BOARD_NEW, osFlagsWaitAny, 2 * MOTOR_MS);       /*    칠판 새로 적힐 때까지 */
        code = A_TILT.alarm;
        if (id == 5) code = B_TILT.alarm;
    }
    MB_Read(id, PA_008, 2, w, MOTOR_RETRY, T_RX_MS);        /* 5. 벽 위치 (0 잡기 전에) */
    *deg = (int32_t)(((uint32_t)w[0] << 16) | w[1]) * 360 / (TM_PULSE * TM_GEAR);   /*    펄스 → 도 */
    TM_AlarmReset(id);                                      /* 6. 멈춤 · 알람 풀기 · 서보 켜기 · 벽 = 0 */
    write16(id, PA_102, ma);                                /* 7. 전류 되돌림 */
    osDelay(TM_ENABLE_MS);                                  /* 8. 서보가 다 켜질 때까지 (짧으면 다음 출발 명령을 놓침, 12/03) + 칠판이 0 으로 다시 적힘 */
    return code == 5;
}

/* 켤 때 설정 : 고장이면 0 → 움직이는 중이면 멈춤 → 서보 켜기 → 방향 · 1바퀴 펄스 · 시작 rpm · 편차 알람 */
int TM_Init(uint8_t id)
{
    uint16_t drive = 0;

    if (MB_Read(id, PA_004, 1, &drive, MOTOR_RETRY, T_RX_MS) == 0) return 0;   /* 대답 없음 */
    if (drive & TM_FAULT) return 0;
    if (drive & TM_RUN) TM_Stop(id);
    if ((drive & TM_ENABLE) == 0) write16(id, PA_04F, ENABLE);

    return write16(id, PA_022, 1)
        && write16(id, PA_023, TM_PULSE)
        && write16(id, PA_033, TM_START_RPM)
        && write16(id, PA_10A, 4000);           /* [현장] 위치 편차 알람 기준 (12/07 2000 → 4000 : 빠른 JOG 에서 잠깐 밀려도 가짜 벽 안 남. 진짜 벽은 차이가 계속 벌어져 알람 5) */
}

/* (Bus_Task) 틸트 → 칠판 A_TILT (2) · B_TILT (5) : PA_004 부터 6칸을 한 번만 (MOTOR_WAIT_MS). 받으면 1
   못 받으면 칠판은 그대로 두고 miss 만 올림 (다음 바퀴에 다시) */
int TM_Read(uint8_t id)
{
    uint16_t w[TM_MAP_COUNT];   /* 0 상태 · 1 알람 · 2 · 3 (안 씀) · 4 위치 위 · 5 위치 아래 */
    int32_t deg;

    if (MB_Read(id, PA_004, TM_MAP_COUNT, w, 1, MOTOR_WAIT_MS) == 0) {
        if (id == 2) { A_TILT.miss++;  if (A_TILT.miss >= MOTOR_MISS) A_TILT.known = 0; }
        if (id == 5) { B_TILT.miss++;  if (B_TILT.miss >= MOTOR_MISS) B_TILT.known = 0; }
        return 0;
    }
    deg = (int32_t)(((uint32_t)w[4] << 16) | w[5]) * 360 / (TM_PULSE * TM_GEAR);   /* 펄스 → 도 */
    if (id == 2) { A_TILT.state = w[0];  A_TILT.alarm = w[1];  A_TILT.pos = deg;  A_TILT.miss = 0; }
    if (id == 5) { B_TILT.state = w[0];  B_TILT.alarm = w[1];  B_TILT.pos = deg;  B_TILT.miss = 0; }
    return 1;
}
