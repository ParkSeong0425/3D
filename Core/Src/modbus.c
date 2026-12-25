/*
 * modbus.c : 모터 글 모양 (Modbus RTU) — a_motor · t_motor 가 씀
 *
 *  모터선 (UART2) = 열쇠 하나 (Uart2Lock, 12/11) : 선을 쓰려면 열쇠 잡기 → 묻고 받기 → 열쇠 놓기
 *    열쇠가 남에게 있으면 최대 LOCK_WAIT_MS (comm.h) 기다리고, 못 잡으면 실패 0 (무한히 안 기다림)
 *    누가 불러도 같음 (Bus_Task 칠판 읽기 · Motor A · B 명령 · CLI · E_S)
 *
 *  MB_Crc    CRC16 계산 (글 끝 2바이트)
 *  MB_Read   FC03 읽기 : [ID][03][reg H][reg L][00][qty][CRC L][CRC H] → 대답 [ID][03][qty×2][데이터 …][CRC L][CRC H]
 *  MB_Write  06 · 10 쓰기 : 드라이브 칸에 값을 넣음
 *
 *  32비트 값을 두 칸으로 나누는 순서 (위 칸 먼저 / 아래 칸 먼저) 는 드라이브마다 달라서 모터 파일이 정함
 *
 *  ── 모터선 고칠 때 볼 곳 ──
 *    읽기 (칠판)   Board_Read (app_freertos.c 맨 아래) → a_motor.c AM_Read · t_motor.c TM_Read → 칠판 usart.h MOTOR
 *    알람          alarm.c Alarm_Drive (놓침 3바퀴 → 05 ~ 07 · 6대 다 11 · 드라이브 알람 02 ~ 04)
 *    쓰기 (명령)   a_motor · t_motor → 여기 line (열쇠 · 글 · 다시 묻기 · 검사) → usart.c UART2_Xfer (선 · DMA)
 *    숫자          comm.h MOTOR_MS · MOTOR_WAIT_MS · MOTOR_MISS · LOCK_WAIT_MS
 */
#include "main.h"           /* Uart2LockHandle (CubeMX) */
#include "modbus.h"
#include "usart.h"          /* UART2_Xfer (선 · DMA), MOTOR_RETRY, comm.h */
#include <string.h>         /* memcmp */

/* CRC16 Modbus : 0xFFFF 에서 시작, 바이트마다 8번 밀면서 0xA001 로 섞음 */
uint16_t MB_Crc(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;     /* 맨 아래 비트 1 : 밀고 섞음 */
            else         crc = crc >> 1;                /* 0 : 밀기만 */
        }
    }
    return crc;
}

/* 선으로 한 명령 : 글 만들기 → 열쇠 잡기 → tries 번 묻고 받기 → 열쇠 놓기. 성공 1 / 실패 0 (열쇠 못 잡음 포함)
   fc = 0x03 읽기 / 0x10 쓰기 (1칸이면 06 으로). data = 쓰기 : 보낼 값 / 읽기 : 받은 값 넣을 곳
   읽기 대답 = ID · 03 · 길이 · 데이터 · CRC / 쓰기 대답 = 06 은 보낸 것 그대로 · 10 은 ID · 10 · 주소 · 칸 수 (앞 6바이트가 보낸 것과 같음) */
static int line(uint8_t id, uint8_t fc, uint16_t reg, uint8_t qty, uint16_t *data, uint8_t tries, uint32_t wait_ms)
{
    uint8_t tx[32], rx[32];                 /* 보낼 글 (워드 11개까지) · 받을 글 (읽기 13칸까지) */
    uint16_t tn, rn, crc;
    int ok = 0;

    tx[0] = id;  tx[2] = reg >> 8;  tx[3] = reg & 0xFF;                     /* 1. 글 만들기 */
    if (fc == 0x03) {                                                       /*    03 읽기 */
        tx[1] = 0x03;  tx[4] = 0;  tx[5] = qty;
        tn = 6;  rn = 5 + qty * 2;
    }
    else if (qty == 1) {                                                    /*    06 한 칸 */
        tx[1] = 0x06;  tx[4] = data[0] >> 8;  tx[5] = data[0] & 0xFF;
        tn = 6;  rn = 8;
    }
    else {                                                                  /*    10 여러 칸 */
        tx[1] = 0x10;  tx[4] = 0;  tx[5] = qty;  tx[6] = qty * 2;
        for (uint8_t i = 0; i < qty; i++) {
            tx[7 + i * 2] = data[i] >> 8;  tx[8 + i * 2] = data[i] & 0xFF;  /* 값 : 큰 바이트 먼저 */
        }
        tn = 7 + qty * 2;  rn = 8;
    }
    crc = MB_Crc(tx, tn);
    tx[tn] = crc & 0xFF;  tx[tn + 1] = crc >> 8;                            /*    CRC 만 작은 바이트 먼저 */
    tn = tn + 2;

    if (osMutexAcquire(Uart2LockHandle, LOCK_WAIT_MS) == osOK) {            /* 2. 열쇠 (못 잡으면 실패) */
        for (uint8_t n = 0; n < tries && ok == 0; n++) {
            if (UART2_Xfer(tx, tn, rx, rn, wait_ms) == 0) continue;         /* 3. 묻고 받기 (안 오면 다시) */
            if (MB_Crc(rx, rn - 2) == rx[rn - 2] + rx[rn - 1] * 256) {      /* 4. CRC */
                if (fc == 0x03 && rx[0] == id && rx[1] == 0x03 && rx[2] == qty * 2) {   /* 읽기 : 누가 · 기능 · 길이 */
                    for (uint8_t i = 0; i < qty; i++)
                        data[i] = ((uint16_t)rx[3 + i * 2] << 8) | rx[4 + i * 2];   /* 칸마다 큰 바이트 먼저 */
                    ok = 1;
                }
                if (fc == 0x10 && memcmp(rx, tx, 6) == 0) ok = 1;           /* 쓰기 : 앞 6바이트 같음 */
            }
        }
        osMutexRelease(Uart2LockHandle);                                    /* 5. 열쇠 놓기 */
    }
    return ok;
}

/* 읽기 : reg 부터 qty 칸 → out. tries = 묻는 횟수, wait_ms = 대답 기다림. 받으면 1 */
int MB_Read(uint8_t id, uint16_t reg, uint8_t qty, uint16_t *out, uint8_t tries, uint32_t wait_ms)
{
    return line(id, 0x03, reg, qty, out, tries, wait_ms);
}

/* 쓰기 : data[] 를 reg 부터 reg_gaesu 칸에 (1칸 06 · 여러 칸 10), MOTOR_RETRY 번. 받으면 1 */
int MB_Write(uint8_t id, uint16_t reg, uint8_t reg_gaesu, const uint16_t *data, uint32_t wait_ms)
{
    return line(id, 0x10, reg, reg_gaesu, (uint16_t *)data, MOTOR_RETRY, wait_ms);
}
