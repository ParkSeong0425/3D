/*
 * cli.c : UART1 디버그 창 (Tera Term 115200, 로컬 에코 켬 — 보드는 친 글자를 안 돌려보냄)
 *   받기   usart.c 인터럽트가 cli_buf 에 넣음 → CLI_Run (Comm_Task 1ms) 이 꺼내 한 줄 → CLI_Command
 *   명령   축 이름 = 축 글자 + 로더 번호 : y1 · t1 · x1 (로더 A = ID 1 · 2 · 3) / y2 · t2 · x2 (로더 B = ID 4 · 5 · 6) (듀얼 11/23)
 *          x1 init                                               그 드라이브 설정 + 서보 켜기 (움직이기 전에 한 번)
 *          y1 mm %     예) y1 360 3                               원점에서 360mm 자리로 (Y · X 같음) · 3%
 *          x1 주소     예) x1 0B07                                레지스터 읽기 16 · 32비트 (16진수)
 *          HOME                                                  PC I 와 같음 : 6대 멈춤 → 재부팅 → 켤 때 원점 (긴급정지 눌림만 안 됨, 12/10)
 *          y1 home  ·  y2 home                                   Y 원점 (벽). X 는 HOME 으로 · 틸트는 보류 (TL57, 다음 주)
 *          x1 jog 1 3  ·  x1 jog 0                               JOG 코드 + 쪽 3% · 멈춤 (멈출 때 꼭 jog 0 또는 stop, 11/26)
 *          stop                                                  6대 멈춤 (E_S). 원점 (home) 중에는 CLI 가 멈춰 있어서 안 먹음
 *          DATA                                                   6대 주요 레지스터 한 번에 + RAM (힙 · 태스크 스택 가장 적게 남았던 양)
 *          IP  ·  FRAM                                           저장된 네트워크 · FRAM 값 (끝에 [FY] · [FX] 로더 위치)
 *          MANJAE                                                만재 렉 1 ~ 4 · 1 ~ 4단 + 보드 두 장 대답 (바뀌면 저절로도 나옴, 12/23)
 *          CAN3  ·  DI8  ·  HMI  ·  RFID                          통신 보기 : CAN3 오류 · 만재 보드 원본 · 화면 원본 · 카드 리더 4개 (12/23)
 *          DI8 CLEAR                                              만재 센서를 뽑거나 옮긴 뒤 : 꽂힌 포트 다시 찾기
 *          DI8 SET 2 0F 0                                         만재 보드 2 : 정해 둘 포트 (16진수) · 감지 값. FRAM 에 남음 (기본 00 0)
 *          LAMP TEST R · G · Y · ALL · OFF   /   LAMP AUTO        램프 시험 (서 있을 때만) / 끝내기
 *          FRAMCLR                                 FRAM 로더 위치 지우기 (실제와 다를 때 → 다음 HOME 은 Y 원점부터, 11/27)
 *   읽는 동안 Comm_Task 가 멈춤 (PC 통신도) → 모터가 서 있을 때만
 *   원점 결과 · 통신 실패 · 2500 끊김 이유는 CLI 가 아니라 로그 50001 (debug.c)
 */
#include "cli.h"
#include "a_motor.h"
#include "t_motor.h"        /* 틸트 TL57 : t1 · t2 이동 · jog · init · 레지스터 읽기 (12/02) */
#include "run.h"           /* E_S (stop : 6대 멈춤) */
#include "status.h"        /* state (HOME : 긴급정지 확인 · 문 닫음, 12/10) */
#include "debug.h"         /* Log_Debug (HOME 재부팅 로그) */
#include "save.h"
#include "manjae.h"         /* manjae_char · di8 (MANJAE · DI8 명령) */
#include "rfid.h"           /* card_rx · card_miss · card_on (RFID 명령) */
#include "fdcan.h"          /* can3 (CAN3 명령) */
#include "lamp.h"           /* Lamp_Test · lamp_ack (LAMP · CAN3 명령) */
#include "hmi.h"            /* hmi_info · hmi_tx (HMI 명령) */
#include "comm.h"           /* MANJAE_MISS */
#include "fram.h"           /* FRAM_YRead · FRAM_XRead (FRAM 명령의 [FY] · [FX] 줄) */
#include "usart.h"
#include "FreeRTOS.h"       /* xPortGetMinimumEverFreeHeapSize (DATA 의 RAM 줄) */
#include <stdio.h>
#include <string.h>

#define CLI_SIZE 32         /* 한 줄 최대 글자 (명령은 길어야 10글자 정도) */

/* UART1 출력 */
static void CLI_Print(const char *text)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)text, strlen(text), 100);
}


/* 실행 결과 출력 : 이름 + OK / ERR  예) X_MOVE OK */
static void CLI_Result(const char *name, int ok)
{
    char text[32];

    snprintf(text, sizeof(text), "%s %s\r\n> ", name, ok ? "OK" : "ERR");
    CLI_Print(text);
}


/* FRAM 배열 출력 */
static void CLI_List(const char *name, int32_t *data, int count, int max)
{
    char buf[32];

    CLI_Print(name);

    if (count > max)
        count = max;

    for (int i = 1; i <= count; i++)                 /* FRAM 표는 1 번 칸부터 ([0] 안 씀) */
    {
        snprintf(buf, sizeof(buf), "%ld ", (long)data[i]);
        CLI_Print(buf);
    }

    CLI_Print("\r\n");
}


/* FRAM 저장값 출력 */
static void CLI_FRAM(void)
{
    char buf[500];
    int a_y, b_y;               /* FRAM 로더 Y 높이 mm (A · B) */
    int a_x, b_x;               /* FRAM 로더 X 위치 mm (A · B) */
    int a_t, b_t;               /* FRAM 틸트 벽 → 가운데 각도 도 (A · B, 12/03) */

    snprintf(buf, sizeof(buf),
             "\r\n[FS]\r\n"
             "RACK         = %d\r\n"
             "TYPE         = %c\r\n"
             "CHANNEL      = %d\r\n"
             "IN_X         = %d\r\n"
             "IN_Y         = %d\r\n"
             "LEFT_X       = %d\r\n"
             "LEFT_Y       = %d\r\n"
             "RIGHT_X      = %d\r\n"
             "RIGHT_Y      = %d\r\n"
             "\r\n[FP]\r\n"
             "IN_X = %ld\r\n",
             save.fs.rack,
             save.fs.type,
             save.fs.rack_channel,
             save.fs.in_x,
             save.fs.in_y,
             save.fs.left_x,
             save.fs.left_y,
             save.fs.right_x,
             save.fs.right_y,
             (long)save.fp.in_x);

    CLI_Print(buf);

    CLI_List("IN_Y = ", save.fp.in_y, save.fs.in_y, 5);             /* FRAM 배열 그대로 */
    CLI_List("LEFT_X = ", save.fp.left_x, save.fs.left_x, 9);
    CLI_List("LEFT_Y = ", save.fp.left_y, save.fs.left_y, 9);
    CLI_List("RIGHT_X = ", save.fp.right_x, save.fs.right_x, 9);
    CLI_List("RIGHT_Y = ", save.fp.right_y, save.fs.right_y, 9);

    snprintf(buf, sizeof(buf),
             "\r\n"
             "LIFT Y OFFSET = %ld\r\n"
             "TILT ANGLE    = %ld\r\n"
             "TILTING Y     = %ld\r\n"
             "TILTING SPEED = %ld\r\n"
             "Y OFFSET      = %ld\r\n"
             "TILT OFFSET   = %ld\r\n"
             "X OFFSET      = %ld\r\n"
             "SPEED X       = %ld\r\n"
             "SPEED TILT    = %ld\r\n"
             "SPEED Y       = %ld\r\n"
             "ACCDEC X      = %ld\r\n"
             "ACCDEC TILT   = %ld\r\n"
             "ACCDEC Y      = %ld\r\n"
             "SAFE X        = %ld\r\n"
             "SAFE Y        = %ld\r\n",
             (long)save.fp.lift_y_offset,
             (long)save.fp.tilt_angle,
             (long)save.fp.tilting_y,
             (long)save.fp.tilting_y_speed,
             (long)save.fp.y_offset,
             (long)save.fp.tilt_offset,
             (long)save.fp.x_offset,
             (long)save.fp.speed_x,
             (long)save.fp.speed_tilt,
             (long)save.fp.speed_y,
             (long)save.fp.accdec_x,
             (long)save.fp.accdec_tilt,
             (long)save.fp.accdec_y,
             (long)save.fp.safe_x,
             (long)save.fp.safe_y);

    CLI_Print(buf);

    /* [FY] · [FX] 로더 Y 높이 · X 위치 (run.c REG_FRAM 이 원점 뒤 1초마다 적음, 11/27) : 적힌 적 없으면 "모름" */
    if (FRAM_YRead(&a_y, &b_y))
        snprintf(buf, sizeof(buf), "\r\n[FY]\r\nA_Y = %d mm\r\nB_Y = %d mm\r\n", a_y, b_y);
    else
        snprintf(buf, sizeof(buf), "\r\n[FY]\r\nA_Y · B_Y = 모름 (HOME 끝나고 1초부터 적힘)\r\n");
    CLI_Print(buf);
    if (FRAM_XRead(&a_x, &b_x))
        snprintf(buf, sizeof(buf), "[FX]\r\nA_X = %d mm\r\nB_X = %d mm\r\n", a_x, b_x);
    else
        snprintf(buf, sizeof(buf), "[FX]\r\nA_X · B_X = 모름 (HOME 끝나고 1초부터 적힘)\r\n");
    CLI_Print(buf);
    if (FRAM_TRead(&a_t, &b_t))                                 /* [FT] 틸트 벽 → 가운데 (원점 센서 없을 때 임시, 0 이면 다음 HOME 때 다시 잼) */
        snprintf(buf, sizeof(buf), "[FT]\r\nA_T = %d deg\r\nB_T = %d deg\r\n> ", a_t, b_t);
    else
        snprintf(buf, sizeof(buf), "[FT]\r\nA_T · B_T = 모름 (HOME 때 켤 때 자리를 가운데로 보고 잼)\r\n> ");
    CLI_Print(buf);
}


/* (디버그) 레지스터 하나 읽어 한 줄 출력 : id = 드라이브 주소 1 ~ 6, qty 1 = 16bit / 2 = 32bit (아래 칸 먼저는 AM_ReadReg 가 합침)
   읽으면 1 / 대답 없음 0 */
static int reg_line(uint8_t id, uint16_t reg, uint8_t qty, const char *name)
{
    int32_t value = 0;
    uint16_t w[2] = {0};        /* 틸트 (TL57) 받은 칸 : 위 칸 먼저 */
    char buf[64];
    int ok;

    if (id == 2 || id == 5) {                                           /* 틸트 = TL57 (12/02) */
        ok = TM_ReadReg(id, reg, w, qty);
        value = w[0];
        if (qty == 2) value = (int32_t)(((uint32_t)w[0] << 16) | w[1]);
    }
    else ok = AM_ReadReg(id, reg, &value, qty, MOTOR_RETRY, Y_RX_MS);  /* AIM : 3번 묻기 · 아래 칸 먼저 */

    if (ok) snprintf(buf, sizeof(buf), " %04X %-14s = %ld (0x%lX)\r\n", reg, name, (long)value, (unsigned long)value);
    else    snprintf(buf, sizeof(buf), " %04X %-14s = FAIL\r\n", reg, name);
    CLI_Print(buf);
    return ok;
}

/* (디버그) DATA : 6대 주요 레지스터를 한 번에 출력
   대마다 첫 줄이 대답 없으면 나머지는 안 물음 (줄마다 대답 없음 시간을 버리지 않게)
   Comm_Task 라 읽는 동안 PC 통신이 멈춤 → 모터가 서 있을 때만 */
static void CLI_Data(void)
{
    char buf[100];

    for (uint8_t id = 1; id <= Dual_ID; id++) {
        snprintf(buf, sizeof(buf), "\r\n[ID %d]\r\n", id);
        CLI_Print(buf);
        if (id == 2 || id == 5) {                                       /* 틸트 = TL57 (12/02) */
            if (reg_line(id, 0x0004, 1, "PA_004 state")) {
                reg_line(id, 0x0005, 1, "PA_005 alarm");
                reg_line(id, 0x0008, 2, "PA_008 pulse");
            }
        }
        else if (reg_line(id, 0x0509, 1, "pulse/rev")) {                /* H05_09 : 320 이어야 */
            reg_line(id, 0x0B07, 2, "position pulse");
            reg_line(id, 0x0B22, 1, "fault");
            reg_line(id, 0x0B05, 1, "DO state");
            reg_line(id, 0x051F, 1, "home mode");
            reg_line(id, 0x053A, 1, "home torque");
            reg_line(id, 0x0515, 1, "done gap");
            reg_line(id, 0x0C02, 1, "baud code");
            reg_line(id, 0x0709, 1, "torque max +");                    /* H07_09 · H07_10 : X 는 X_TORQUE_MAX (11/26) */
            reg_line(id, 0x070A, 1, "torque max -");
            if (id == 3 || id == 6) {                                   /* X 만 : 한 바퀴 (690) 어긋날 때 찾기 (12/25) */
                reg_line(id, 0x110C, 2, "target pulse");                /*   H11_12 드라이브가 마지막에 받은 목표 (position pulse 와 비교) */
                reg_line(id, 0x0B46, 1, "encoder turns");               /*   H0B_70 엔코더 바퀴 수 (- 는 65536 에서 뺀 값 : 65529 = -7) */
                reg_line(id, 0x0B47, 2, "encoder angle");               /*   H0B_71 한 바퀴 안의 자리 (0 ~ 131071) */
            }
        }
        {
            int32_t pos = A_Y.pos;                                      /* 칠판 (Bus_Task) : X 는 묶어 읽기 — 위 0B07 과 같아야 (11/26). X 가 690 씩 다르면 = 밀린 한 바퀴를 빼 준 것 (12/25) */
            int16_t torque = A_Y.torque;
            if (id == 2) { pos = A_TILT.pos;  torque = A_TILT.torque; }
            if (id == 3) { pos = A_X.pos;     torque = A_X.torque; }
            if (id == 4) { pos = B_Y.pos;     torque = B_Y.torque; }
            if (id == 5) { pos = B_TILT.pos;  torque = B_TILT.torque; }
            if (id == 6) { pos = B_X.pos;     torque = B_X.torque; }
            snprintf(buf, sizeof(buf), " board    pos %ld  torque %d (0.1%%)\r\n", (long)pos, torque);
        }
        CLI_Print(buf);
    }

    /* 로더 상태 (12/15 : 멈췄을 때 누가 무엇을 기다리는지) : 하는 일 · 움직임 · 찜 점 · 목표 · 기다린 시간 · 큐 주문 수 / 기계 상태 */
    for (int n = 1; n <= 2; n++) {
        char d1 = (char)(dual_roder[n].now_doing >> 8);                 /* 두 글자 명령 (MI · MO · PO) 앞 글자, 한 글자 상태면 0 */
        char d2 = (char)(dual_roder[n].now_doing & 0xFF);
        unsigned long wait_ms = 0;
        osMessageQueueId_t q = MoveQueueHandle;
        if (d1 == 0) d1 = ' ';
        if (dual_roder[n].wait_start) wait_ms = (unsigned long)(osKernelGetTickCount() - dual_roder[n].wait_start);
        if (n == 2) q = MoveQueueBHandle;
        snprintf(buf, sizeof(buf), "[loader %c] doing %c%c  moving %d  way %d/%d  go %d %d  wait %lu ms  queue %lu  rack %d\r\n",
                 'A' + n - 1, d1, d2, dual_roder[n].moving, dual_roder[n].way_now, dual_roder[n].way_n,
                 dual_roder[n].go_x, dual_roder[n].go_y, wait_ms, (unsigned long)osMessageQueueGetCount(q), dual_roder[n].rack);
        CLI_Print(buf);
    }
    snprintf(buf, sizeof(buf), "[machine] state %c\r\n", state.now);
    CLI_Print(buf);

    /* RAM 재기 : 켠 뒤 가장 적게 남았던 양 (0 에 가까우면 넘치기 직전 → ioc 에서 늘림 / 많이 남으면 나중에 줄여도 됨) */
    snprintf(buf, sizeof(buf), "[RAM] min free  heap %u B  stack Event %lu B  Motor %lu B  Comm %lu B\r\n",
             (unsigned)xPortGetMinimumEverFreeHeapSize(),                /* 힙 20KB 중 (ioc TOTAL_HEAP_SIZE) */
             (unsigned long)osThreadGetStackSpace(Event_TaskHandle),     /* 태스크 스택 (ioc Tasks) */
             (unsigned long)osThreadGetStackSpace(Motor_TaskHandle),
             (unsigned long)osThreadGetStackSpace(Comm_TaskHandle));
    CLI_Print(buf);
    CLI_Print("> ");
}

/* 만재 한 줄 : 렉 1 ~ 4 마다 1 ~ 4단 (1 = 손 닿음 · 만재) — 명령 MANJAE / 만재가 바뀌면 저절로 (manjae.c Manjae_event_text, 12/23) */
void CLI_Manjae(void)
{
    char buf[48];

    CLI_Print("\r\nMANJAE");
    for (int rack = 1; rack <= 4; rack++) {
        snprintf(buf, sizeof(buf), "  [%d] %c%c%c%c", rack, manjae_char(rack, 1), manjae_char(rack, 2), manjae_char(rack, 3), manjae_char(rack, 4));
        CLI_Print(buf);
    }
    CLI_Print("\r\n> ");
}

/* 원본 한 줄 : 이름 + 길이 + 16진수들  예) RX 5 : 02 31 30 31 03 */
static void hex_line(const char *name, const volatile uint8_t *data, int count)
{
    char buf[24];

    snprintf(buf, sizeof(buf), " %-8s %2d :", name, count);
    CLI_Print(buf);
    for (int i = 0; i < count; i++) {
        snprintf(buf, sizeof(buf), " %02X", data[i]);
        CLI_Print(buf);
    }
    CLI_Print("\r\n");
}

/* CAN3 : 보낸 · 받은 수, 오류, 보드 세 장이 대답하는지 (12/23)
   tx = 보내기 칸에 넣은 수 (상대가 받았다는 뜻 아님) / 대답은 board · lamp 줄을 봄 */
static void CLI_Can3(void)
{
    static const char *const name[7] = { "none", "stuff", "form", "ack (no board)", "bit1", "bit0", "crc" };
    char buf[110];

    snprintf(buf, sizeof(buf), "\r\n[CAN3 250k]\r\n tx %lu  tx fail %lu  tx free %lu/3  rx %lu\r\n",
             (unsigned long)can3.tx, (unsigned long)can3.tx_fail, (unsigned long)HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3), (unsigned long)can3.rx);
    CLI_Print(buf);
    snprintf(buf, sizeof(buf), " TEC %lu  REC %lu  last error %lu %s  passive %lu  bus off %lu\r\n",
             (unsigned long)can3.tec, (unsigned long)can3.rec, (unsigned long)can3.last_error, name[can3.last_error],
             (unsigned long)can3.passive, (unsigned long)can3.bus_off);
    CLI_Print(buf);
    snprintf(buf, sizeof(buf), " restart %lu  start fail %lu\r\n", (unsigned long)can3.restart, (unsigned long)can3.on_fail);
    CLI_Print(buf);

    for (int n = 1; n <= 2; n++) {
        snprintf(buf, sizeof(buf), " board %d  answer %lu  ", n, (unsigned long)di8[n].rx);
        CLI_Print(buf);
        if (di8[n].rx > 0 && di8[n].miss < MANJAE_MISS) CLI_Print("OK\r\n");
        else                                            CLI_Print("NO ANSWER\r\n");
    }
    snprintf(buf, sizeof(buf), " lamp 101 answer %lu  ", (unsigned long)lamp_ack.count);
    CLI_Print(buf);
    if (lamp_ack.count == 0)     CLI_Print("NO ANSWER\r\n> ");
    else if (lamp_ack.lost)      CLI_Print("LOST\r\n> ");
    else {
        snprintf(buf, sizeof(buf), "OK  last %lu ms ago\r\n> ", (unsigned long)(osKernelGetTickCount() - lamp_ack.at));
        CLI_Print(buf);
    }
}

/* DI8 : 만재 보드 두 장의 원본 · 설정 · 포트마다 상태 (12/23) */
static void CLI_Di8(void)
{
    char buf[110];

    for (int n = 1; n <= 2; n++) {
        int alive = (di8[n].rx > 0 && di8[n].miss < MANJAE_MISS);       /* 1 = 대답하는 중 */
        uint8_t raw = di8[n].raw;

        snprintf(buf, sizeof(buf), "\r\n[DI8 board %d]  raw 0x%02X  port 1-8 = ", n, raw);
        CLI_Print(buf);
        for (int port = 0; port < 8; port++) {
            if (raw & (1 << port)) CLI_Print("1");
            else                   CLI_Print("0");
        }
        snprintf(buf, sizeof(buf), "\r\n use 0x%02X  plugged 0x%02X  detect = %d  answer %lu", di8[n].use, di8[n].plugged, di8[n].detect, (unsigned long)di8[n].rx);
        CLI_Print(buf);
        if (di8[n].rx > 0) {
            snprintf(buf, sizeof(buf), "  last %lu ms ago", (unsigned long)(osKernelGetTickCount() - di8[n].rx_at));
            CLI_Print(buf);
        }
        if (alive) CLI_Print("  OK\r\n");
        else       CLI_Print("  NO ANSWER\r\n");

        for (int port = 0; port < 8; port++) {
            int rack = manjae_port_rack(n, port + 1);                   /* 순서 = manjae.c Manjae_Order */
            int dan = port % 4 + 1;

            snprintf(buf, sizeof(buf), " port %d  rack %d-%d  ", port + 1, rack, dan);
            CLI_Print(buf);
            if (alive == 0)                         CLI_Print("NO ANSWER\r\n");
            else if (((di8[n].use | di8[n].plugged) & (1 << port)) == 0) CLI_Print("not used\r\n");
            else if (manjae_on(rack, dan))          CLI_Print("DETECT\r\n");
            else                                    CLI_Print("empty\r\n");
        }
    }
    CLI_Print("> ");
}

/* HMI : 화면 (UART4 115200) 보낸 · 받은 원본과 횟수 (12/23) */
static void CLI_Hmi(void)
{
    char buf[110];

    CLI_Print("\r\n[HMI UART4 115200]\r\n");
    hex_line("TX", hmi_tx, 27);
    hex_line("RX last", hmi_info.rx, hmi_info.len);
    hex_line("RX bad", hmi_info.bad, hmi_info.bad_len);
    snprintf(buf, sizeof(buf), " tx %lu  sent %lu  busy %lu\r\n",
             (unsigned long)hmi_info.tx, (unsigned long)hmi_info.tx_done, (unsigned long)hmi_info.tx_fail);
    CLI_Print(buf);
    snprintf(buf, sizeof(buf), " rx ok %lu  bad %lu (old 4 byte %lu)  line error %lu  rx start fail %lu  miss %d\r\n",
             (unsigned long)hmi_info.rx_ok, (unsigned long)hmi_info.rx_bad, (unsigned long)hmi_info.rx_old,
             (unsigned long)hmi_info.line_err, (unsigned long)hmi_info.start_fail, hmi_miss);
    CLI_Print(buf);
    snprintf(buf, sizeof(buf), " button %d  side %c (1 = left A, 0 = right B)\r\n => ", hmi_info.button, hmi_info.side);
    CLI_Print(buf);

    /* 어디가 문제인지 한 줄 (12/23) : 위에서부터 맞으면 끝 */
    if (hmi_info.tx_done == 0)                               CLI_Print("NOT SENDING (main board UART4)");
    else if (hmi_miss < HMI_MISS && hmi_info.rx_old > 0)     CLI_Print("OK, OLD SCREEN PROGRAM (4 byte, JOG = loader A only)");
    else if (hmi_miss < HMI_MISS)                            CLI_Print("OK");
    else if (hmi_info.rx_ok > 0)                             CLI_Print("LOST (was OK before : cable / screen power)");
    else if (hmi_info.rx_bad == 0 && hmi_info.line_err == 0) CLI_Print("NO ANSWER (screen power / A-B wire / screen program)");
    else                                                     CLI_Print("BROKEN BYTES (A-B swapped / GND / noise)");
    CLI_Print("\r\n> ");
}

/* 문자열 명령 처리 */
static void CLI_Command(char *text)
{
    long mm;                    /* 이동 거리 mm (Y_MM 으로 펄스) */
    int persent = 0;            /* 속도 % (jog 0 처럼 안 적으면 0) */
    int dir;                    /* JOG 방향 : 1 = + 쪽 · -1 = 반대 · 0 = 멈춤 (11/26) */
    unsigned int reg;          /* (디버그) 읽을 레지스터 주소 : 0B07 · 0509 (16진수) */
    char axis;                  /* 축 글자 x · y · t */
    int n;                      /* 로더 번호 1 · 2 */
    int id = 0;                 /* 드라이브 주소 1 ~ 6 (축 이름이 아니면 0) */
    char buf[300];

    /* 축 이름 → 드라이브 주소 : y1 1 · t1 2 · x1 3 (로더 A) / y2 4 · t2 5 · x2 6 (로더 B) */
    if (sscanf(text, "%c%d", &axis, &n) == 2) {
        if (axis == 'y' && n == 1) id = 1;
        if (axis == 't' && n == 1) id = 2;
        if (axis == 'x' && n == 1) id = 3;
        if (axis == 'y' && n == 2) id = 4;
        if (axis == 't' && n == 2) id = 5;
        if (axis == 'x' && n == 2) id = 6;
    }

    /* 네트워크 값 */
    if (strcmp(text, "IP") == 0)
    {
        snprintf(buf, sizeof(buf),
                 "\r\n[IP]\r\n"
                 "IP      = %d.%d.%d.%d\r\n"
                 "SUBNET  = %d.%d.%d.%d\r\n"
                 "GATEWAY = %d.%d.%d.%d\r\n"
                 "DEST IP = %d.%d.%d.%d\r\n"
                 "PORT    = %d\r\n"
                 "MODE    = %d\r\n"
                 "TIMEOUT = %lu\r\n> ",
                 save.fi.ip[0], save.fi.ip[1],
                 save.fi.ip[2], save.fi.ip[3],
                 save.fi.sn[0], save.fi.sn[1],
                 save.fi.sn[2], save.fi.sn[3],
                 save.fi.gw[0], save.fi.gw[1],
                 save.fi.gw[2], save.fi.gw[3],
                 save.fi.dip[0], save.fi.dip[1],
                 save.fi.dip[2], save.fi.dip[3],
                 save.fi.port, save.fi.mode,
                 (unsigned long)save.fi.timeout);

        CLI_Print(buf);
        return;
    }

    /* FRAM 값 */
    if (strcmp(text, "FRAM") == 0)
    {
        CLI_FRAM();
        return;
    }

    /* 만재 4렉 × 4단 + 만재 보드 두 장이 대답하는지 (12/23) */
    if (strcmp(text, "MANJAE") == 0)
    {
        for (n = 1; n <= 2; n++) {
            snprintf(buf, sizeof(buf), "board %d : ", n);
            CLI_Print(buf);
            if (di8[n].rx > 0 && di8[n].miss < MANJAE_MISS) CLI_Print("OK\r\n");
            else                                            CLI_Print("NO ANSWER (CAN3 cable / switch / power)\r\n");
        }
        CLI_Manjae();
        return;
    }

    /* 통신 보기 (12/23) */
    if (strcmp(text, "CAN3") == 0) { CLI_Can3(); return; }
    if (strcmp(text, "DI8") == 0)  { CLI_Di8();  return; }
    if (strcmp(text, "HMI") == 0)  { CLI_Hmi();  return; }
    if (strcmp(text, "RFID") == 0)      /* 리더 4개 : 대답하나 · 카드 읽혔나 */
    {
        for (n = 1; n <= 4; n++) {
            snprintf(buf, sizeof(buf), "\r\n rack %d  CAN%d switch %d  answer %lu  card %d  ", n, card_can[n], card_switch[n], (unsigned long)card_rx[n], card_on(n));
            CLI_Print(buf);
            if (card_rx[n] > 0 && card_miss[n] < SENSOR_MS / CARD_MS) CLI_Print("OK");
            else                                                      CLI_Print("NO ANSWER (switch / cable / power)");
        }
        CLI_Print("\r\n> ");
        return;
    }

    /* 센서를 뽑거나 다른 포트로 옮긴 뒤 : 꽂힌 포트 기억 지우기 → 1 ~ 2초 안에 지금 꽂힌 것만 다시 찾음 */
    if (strcmp(text, "DI8 CLEAR") == 0) { di8[1].plugged = 0; di8[2].plugged = 0; CLI_Result("DI8 CLEAR", 1); return; }

    /* 만재 포트 정해 두기 : DI8 SET 2 0F 0 = 보드 2 · 포트 1 ~ 4 (16진수) · 감지하면 0. FRAM 에 남음 (기본 = 00 0 : 꽂힌 포트를 스스로 찾음) */
    if (sscanf(text, "DI8 SET %d %x %d", &n, &reg, &dir) == 3) {
        if (reg > 0xFF || dir < 0 || dir > 1) CLI_Result("DI8 SET", 0);
        else                                  CLI_Result("DI8 SET", Manjae_Set(n, reg, dir));
        return;
    }

    /* 램프 시험 : 서 있을 때만. LAMP AUTO 또는 1분 뒤 · 움직이기 시작하면 · 알람이면 평소로 */
    if (strcmp(text, "LAMP TEST R") == 0)   { CLI_Result("LAMP TEST", Lamp_Test('R')); return; }
    if (strcmp(text, "LAMP TEST G") == 0)   { CLI_Result("LAMP TEST", Lamp_Test('G')); return; }
    if (strcmp(text, "LAMP TEST Y") == 0)   { CLI_Result("LAMP TEST", Lamp_Test('Y')); return; }
    if (strcmp(text, "LAMP TEST ALL") == 0) { CLI_Result("LAMP TEST", Lamp_Test('A')); return; }
    if (strcmp(text, "LAMP TEST OFF") == 0) { CLI_Result("LAMP TEST", Lamp_Test('O')); return; }
    if (strcmp(text, "LAMP AUTO") == 0)     { CLI_Result("LAMP AUTO", Lamp_Test(0));   return; }

    /* FRAM 로더 위치 지우기 (11/27): FRAM 높이가 실제와 다를 때 → 다음 HOME 은 Y 원점부터 (떼어 놓고). 칠판도 "모름" 으로 (안 그러면 바로 다시 적음) */
    if (strcmp(text, "FRAMCLR") == 0)
    {
        A_Y.known = 0;  A_X.known = 0;  B_Y.known = 0;  B_X.known = 0;   /* 지금 칠판 위치 안 믿음 → FRAM 에 안 적음 */
        A_Y.fram_add = 0;  B_Y.fram_add = 0;                              /* FRAM 으로 더한 높이 없앰 */
        CLI_Result("FRAMCLR", clearFRAM());
        return;
    }

    /* 원점 : HOME = PC I 와 같은 순서 (12/10) → 긴급정지 버튼 눌림만 안 됨 / 늘 : 문 닫음 → 6대 멈춤 → 재부팅
       → 켜지면 모터 6대 대답 기다림 → 드라이브 알람 리셋 → 원점 (app_freertos.c Comm_Task · run.c motor_basic_init) */
    if (strcmp(text, "HOME") == 0)
    {
        if (state.now == 'E') { CLI_Result("HOME", 0); return; }   /* 긴급정지 버튼 눌림 : 사람이 풀어야 함 */
        state.now = 'A';                    /* 1. 모터 문 닫음 (Motor_Stop = 1) : 로더 태스크가 새 이동을 못 보냄 */
        E_S();                              /* 2. 6대 멈춤 */
        Log_Debug(LOG_I_REBOOT);
        CLI_Result("HOME", 1);
        osDelay(200);                       /*    CLI 글자가 나갈 시간 */
        NVIC_SystemReset();                 /* 3. 재부팅 → 켤 때 원점 */
    }

    /* 모터 이동 : 축 숫자 속도%  예) y1 360 3 = 원점에서 360mm 자리로 / x1 1460 3 = 1460mm 자리로 (X · Y 다 절대, 12/25). 먼저 init
       X (3 · 6) = x_move / Y = y_move / 틸트 (2 · 5) = TM_Move, 숫자 = 도 (t1 30 3 = 30도 자리로, 12/02) */
    /* 12/21 : CLI 로 움직이면 수동 'M' → 로더 태스크가 스스로 안 움직임 (20 → W) · PC 이동 NAK. 운전 · 멈춤 · 원점 중엔 안 받음. 다 하면 HOME */
    if (id && sscanf(text, "%c%d %ld %d", &axis, &n, &mm, &persent) == 4) {
        if (state.now == 'R' || state.now == 'S' || state.now == 'H') { CLI_Result("MOVE", 0); return; }   /* 운전 중 : CLI 이동 안 받음 */
        if (state.now == 'W' || state.now == 'I') { state.prev = state.now;  state.now = 'M'; }            /* 수동으로 */
        //if (id == 2 || id == 5) CLI_Result("MOVE", TM_Move(id, mm, persent));   /* [틸트끔] 이 줄을 풀면 아래 한 줄은 지움 */
        if (id == 2 || id == 5) CLI_Result("MOVE", 0);      /* 틸트 이동 안 받음 (긴급정지가 틸트를 안 세우는 동안) */
        else if ((id == 3 || id == 6) && x_move(id, X_MM(mm), persent)) CLI_Result("MOVE", AM_Arrive(id, X_MM(mm)));   /* 도착까지 (1초 안 움직이면 다시 보냄, 최대 MOVE_MS) */
        else if (id == 1 || id == 4) CLI_Result("MOVE", y_move(id, Y_MM(mm), persent) && AM_Arrive(id, Y_MM(mm)));
        else CLI_Result("MOVE", 0);                         /* X 이동 명령 실패 */
    }

    /* JOG : t1 jog 1 3 (+ 쪽 3%) · t1 jog -1 3 (반대) · t1 jog 0 (멈춤). + = Y 위 · x2 쪽 / 틸트 + = 왼쪽 (TM_Jog, 방향 확인 전)
       ⚠ 켜 둔 채 CLI 로 돌아옴 → 멈출 때 꼭 jog 0 (또는 stop) (11/26) */
    else if (id && sscanf(text, "%c%d jog %d %d", &axis, &n, &dir, &persent) >= 3) {
        if (dir && (state.now == 'R' || state.now == 'S' || state.now == 'H')) { CLI_Result("JOG", 0); return; }   /* 운전 중 : 안 받음 (jog 0 멈춤은 늘 받음) */
        if (dir && (state.now == 'W' || state.now == 'I')) { state.prev = state.now;  state.now = 'M'; }          /* 수동으로 (12/21) */
        if ((id == 2 || id == 5) && dir == 0) CLI_Result("JOG", TM_Stop(id));    /* 틸트 멈춤 */
        //else if (id == 2 || id == 5) CLI_Result("JOG", TM_Jog(id, dir, persent));   /* [틸트끔] 이 줄을 풀면 아래 한 줄은 지움 */
        else if (id == 2 || id == 5) CLI_Result("JOG", 0);  /* 틸트 JOG 안 받음 */
        else CLI_Result("JOG", AM_Jog(id, dir, persent));
    }

    /* Y 원점 : y1 home · y2 home → 출발 → 끝날 때까지 물음 (최대 60초, 그동안 CLI 는 기다림). X 는 HOME 으로 · 틸트는 보류 (TL57, 다음 주) */
    else if (id && axis == 'y' && strstr(text, "home")) {
        uint32_t start = osKernelGetTickCount();            /* 출발 시각 */
        int ok;
        if (state.now == 'R' || state.now == 'S' || state.now == 'H') { CLI_Result("HOME", 0); return; }   /* 운전 중 : 안 받음 (12/21) */
        if (state.now == 'W' || state.now == 'I') { state.prev = state.now;  state.now = 'M'; }            /* 수동으로 */
        ok = y_home(id);                                    /* 출발 */
        while (ok && home_end(id) == 0) {                   /* 닿고 5cm 가서 0 잡을 때까지 */
            if (osKernelGetTickCount() - start > 60000) { AM_Stop(id); ok = 0; }   /* 60초 넘음 : 멈추고 실패 */
            osDelay(20);                                    /* 쉬었다 다시 묻기 (버스 비워 두기) */
        }
        CLI_Result("HOME", ok);
    }

    /* 설정 + 서보 켜기 : x1 init (움직이기 전에 축마다 한 번) */
    else if (id && strstr(text, "init")) {
        if (id == 2 || id == 5) CLI_Result("INIT", TM_Init(id));      /* 틸트 = TL57 (12/02) */
        else CLI_Result("INIT", AM_Init(id));
    }

    /* (디버그) 레지스터 읽기 : 축 이름 + 16진수 주소 하나 (숫자 둘이면 위의 이동). H0B_34 = 0B22 처럼 뒤 번호를 16진수로 */
    else if (id && sscanf(text, "%c%d %x", &axis, &n, &reg) == 3) {   /* x1 0B07 */
        reg_line(id, (uint16_t)reg, 1, "16bit");
        reg_line(id, (uint16_t)reg, 2, "32bit");
        CLI_Print("> ");
    }

    /* (디버그) 6대 주요 레지스터 한 번에 */
    /* 멈춤 : stop → 6대 다 멈춤 (run.c E_S, 따로 다 보냄). 알람 · 상태는 안 바꿈 → 리셋 없이 바로 다시 움직일 수 있음 */
    else if (strcmp(text, "stop") == 0)
        CLI_Result("STOP", E_S());

    else if (strcmp(text, "DATA") == 0)
        CLI_Data();

    else
        CLI_Print("BAD COMMAND\r\n> ");
}


/* UART1 CLI (Comm_Task 1ms 마다) : 보관함(cli_buf, usart.c 인터럽트가 넣음)에 온 글자를 전부 꺼내 한 줄 만들기
   글자 → 줄에 붙이고 화면에 다시 보여 줌 / 지우기 → 하나 빼고 화면에서도 지움 / 엔터 → 명령 실행 */
void CLI_Run(void)
{
    static char line[CLI_SIZE];             /* 지금 치는 한 줄 */
    static uint8_t index = 0;               /* 줄에서 다음 글자 넣을 칸 */
    static uint8_t tail = 0;                /* 보관함에서 다음에 꺼낼 칸 */
    char c;                                 /* 꺼낸 글자 1개 */

    while (tail != cli_head) {                                  /* 보관함에 글자 있는 만큼 */
        c = cli_buf[tail];
        tail = (tail + 1) % CLI_BUF;                            /* 다음 칸 (끝이면 처음으로) */

        if (c == '\r' || c == '\n') {                           /* 엔터 : 한 줄 끝 */
            if (index == 0) continue;                           /*   빈 줄 (CR 뒤 LF) 은 무시 */
            line[index] = 0;
            index = 0;
            CLI_Print("\r\n");
            CLI_Command(line);
        }
        else if (c == '\b' || c == 0x7F) {                      /* 지우기 (Backspace · Delete) */
            if (index == 0) continue;                           /*   지울 글자 없음 */
            index--;
            CLI_Print(" \b");                                   /*   화면 : Tera Term 이 이미 한 칸 뒤로 감 → 빈칸으로 덮고 다시 뒤로 */
        }
        else if (index < CLI_SIZE - 1) {                        /* 글자 : 줄에 붙이기 (꽉 차면 무시) */
            line[index++] = c;                                  /*   화면은 Tera Term 로컬 에코가 보여 줌 (보드는 안 돌려보냄) */
        }
    }
}
