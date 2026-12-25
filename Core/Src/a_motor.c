#include "a_motor.h"
#include "usart.h"
#include "modbus.h"        /* MB_Read · MB_Write : 글 모양 (11/23 · 25) */
#include "flag.h"          /* BOARD_NEW : 칠판 새로 적음 초인종 */
#include "cmsis_os2.h"
#include "save.h"          /* save.fp 속도 · 가감속 (speed_rpm · accdec_ms) */
#include "status.h"        /* Motor_Stop : 긴급정지 · 알람이면 안 움직임 */
#include "alarm.h"         /* MOVE_MS (AM_Arrive 기다림 제한 30초) */
#include "fram.h"          /* FRAM_YRead : Y init 끝에 FRAM 높이로 칠판 맞춤 (11/27) */
#include "debug.h"         /* Log_Debug · LOG_RETRIG : 출발 신호 다시 보냄 로그 (12/14) */
#include <stdarg.h>
#include <stdlib.h>

/* AIM 레지스터 (이름 = 매뉴얼 번호, 주소 = H 뒤 번호를 16진수로. 12/02) */
#define H02_00      0x0200   /* 제어 방식 */
#define H03_02      0x0302   /* DI1 기능 (여기부터 DI1 ~ DI5 기능 · 논리 10칸) */
#define H03_03      0x0303   /* DI1 논리 : Y 서보 켜기 (12/25) */
#define H03_05      0x0305   /* DI2 논리 : X 서보 켜기 */
#define H03_09      0x0309   /* DI4 논리 : 위치 이동 출발 */
#define H03_11      0x030B   /* DI5 논리 : 비상정지 */
#define H03_16      0x0310   /* DI8 기능 (여기부터 DI8 · DI9 기능 · 논리 4칸) */
#define H03_17      0x0311   /* DI8 논리 : JOG+ */
#define H03_19      0x0313   /* DI9 논리 : JOG- */
#define H04_00      0x0400   /* DO1 기능 */
#define H04_02      0x0402   /* DO2 기능 */
#define H05_00      0x0500   /* 위치 명령 출처 */
#define H05_09      0x0509   /* 모터 1바퀴 펄스 (32bit) */
#define H05_21      0x0515   /* 도착 범위 */
#define H05_30      0x051E   /* 원점 : 4 시작 · 6 지금 자리 0 · 0 멈춤 */
#define H05_31      0x051F   /* 원점 방식 : 10 + 쪽 벽 · 11 - 쪽 벽 (서보 꺼져야 바뀜) */
#define H05_32      0x0520   /* 원점 빠른 속도 */
#define H05_33      0x0521   /* 원점 느린 속도 */
#define H05_34      0x0522   /* 원점 가속 */
#define H05_35      0x0523   /* 원점 시간 제한 */
#define H05_36      0x0524   /* 원점 오프셋 (32bit) */
#define H05_58      0x053A   /* 원점 벽 닿음 토크 */
#define H06_04      0x0604   /* JOG 속도 rpm */
#define H08_02      0x0802   /* 위치 게인 : 크면 빨리 맞추지만 떨림 (매뉴얼 50쪽) */
#define H07_09      0x0709  /* + 토크 제한 (다음 칸 H07_10 = - 토크 제한) */
#define H0B_02      0x0B02   /* 지금 토크 (0.1%) */
#define H0B_05      0x0B05   /* DO 상태 : 1 = DO1 (도착) · 2 = DO2 (원점 닿음) */
#define H0B_07      0x0B07   /* 지금 위치 (32bit, 아래 칸 먼저) */
#define H0B_34      0x0B22   /* 고장 코드 (34 → 0x22) */
#define H0C_00      0x0C00   /* 드라이브 주소 */
#define H0C_02      0x0C02   /* 통신 속도 */
#define H0C_13      0x0C0D   /* EEPROM 저장 */
#define H0D_01      0x0D01   /* 알람 리셋 */
#define H11_00      0x1100   /* 다단 운전 방식 */
#define H11_04      0x1104   /* 이동 방식 : 1 절대 · 0 상대 */
#define H11_12      0x110C   /* 1구간 위치 (여기부터 위치 2칸 · 속도 · 가감속 · 기다림) */
#define OLD_BAUD        57600    /* A motor 공장 설정 */
#define BAUD_CODE       6        /* H0C_02 : 6 = 115200 */
#define SAVE_WAIT       100      /* EEPROM 기록 대기 */

/* 칠판 : 모터 한 대 = 한 묶음 (Bus_Task AM_Read 가 MOTOR_MS 마다 적음. 위치는 펄스, 위 = + · x2 쪽 = +)
   읽고 적을 땐 칸 하나씩 바로 : if (id == 1) A_Y.known = 1; (칸이 따로라 두 태스크가 서로 덮지 않음, 12/02)
   켤 때 miss = MOTOR_MISS (아직 대답 못 받음) → 6대 다 대답하면 0 → Comm_Task 가 그때 원점 (12/10) */
volatile MOTOR A_Y = { .miss = MOTOR_MISS }, A_TILT = { .miss = MOTOR_MISS }, A_X = { .miss = MOTOR_MISS };   /* 1채널 : 모터 1 · 2 · 3 */
volatile MOTOR B_Y = { .miss = MOTOR_MISS }, B_TILT = { .miss = MOTOR_MISS }, B_X = { .miss = MOTOR_MISS };   /* 2채널 : 모터 4 · 5 · 6 */

/* 06 · 10 쓰기 : 줄줄이 받은 값을 칸 배열로 모아 MB_Write 에 넘김 (글 모양 · 다시 묻기 · 검사는 modbus.c, 11/25)
   id = 드라이브 주소 1 ~ 6, qty = 칸 수 (1 = 06 · 2 이상 = 10). 기다림 Y_RX_MS (AIM, comm.h) 는 여기 한 곳 */
static int write_regs(uint8_t id, uint16_t reg, uint8_t qty, ...)
{
    uint16_t data[11];                          /* 쓸 칸들 (MB_Write 한 번에 11칸까지) */
    va_list ap;

    if (qty > 11) return 0;                     /* 너무 많음 */
    va_start(ap, qty);
    for (uint8_t i = 0; i < qty; i++)
        data[i] = (uint16_t)va_arg(ap, int);    /* 값 하나씩 꺼내 칸에 */
    va_end(ap);
    return MB_Write(id, reg, qty, data, Y_RX_MS);
}
/* 03H : 16bit / 32bit 읽기. qty 1 = 16bit / qty 2 = 32bit (아래 칸이 먼저). 읽었으면 1
   tries = 묻는 횟수 · rx_ms = 대답 기다림 (Bus_Task : 1번 · MOTOR_WAIT_MS / 그 밖 · CLI : MOTOR_RETRY · Y_RX_MS)
   (11/26 : 안쪽 read_regs 와 CLI 용 포장 AM_ReadReg 를 하나로) */
int AM_ReadReg(uint8_t id, uint16_t reg, int32_t *out, uint8_t qty, uint8_t tries, uint32_t rx_ms)
{
    uint16_t w[2];                                      /* 받은 칸 : [0] 아래 칸 · [1] 위 칸 */

    if (MB_Read(id, reg, qty, w, tries, rx_ms) == 0) return 0;   /* 글 모양 · 검사는 modbus.c (11/23) */
    if (qty == 1) { *out = w[0]; return 1; }            /* 16비트 */
    *out = (int32_t)(((uint32_t)w[1] << 16) | w[0]);    /* 32비트 : Y(AIM) 는 아래 칸 먼저 (장치 지식) */
    return 1;
}

/* % → rpm : 100% = FP 11 Y 속도 (0 이면 AM_MAX_RPM) */
static int speed_rpm(int percent)
{
    if (save.fp.speed_y == 0) return percent * AM_MAX_RPM / 100;    /* 안 정함 : 기본값 */
    return percent * save.fp.speed_y / 100;                         /* FP 11 */
}

/* 가감속 ms : X (3 · 6) = PC FP 12 첫째 숫자 · Y = 셋째 숫자 (0 이면 AM_ACC_DEC_MS). 12/21 사용자 : Y 만 따로 빠르게 */
static int accdec_ms(uint8_t id)
{
    if ((id == 3 || id == 6) && save.fp.accdec_x) return save.fp.accdec_x;   /* X : FP 12 첫째 */
    if (id == 3 || id == 6) return AM_ACC_DEC_MS;                             /*     안 정함 : 기본값 */
    if (save.fp.accdec_y) return save.fp.accdec_y;                            /* Y : FP 12 셋째 */
    return AM_ACC_DEC_MS;                                                     /*     안 정함 : 기본값 */
}
/* id 통신 확인 : H0C_00 주소가 id 와 같나 */
static int check_id(uint8_t id)
{
    int32_t address;
    return AM_ReadReg(id, H0C_00, &address, 1, MOTOR_RETRY, Y_RX_MS) && address == id;
}

/* 모터 기능 */
static int last_speed[Dual_ID + 1];    /* 대마다 마지막 이동 속도 % (x_move · y_move 가 적음) → AM_Arrive 가 안 움직이면 같은 속도로 다시 보냄 (12/15) */

/* X 이동 (3 A-X · 6 B-X, 11/29) : pulse 자리로 (원점 0 기준, mm 는 X_MM). 보냈으면 1
   (H11_12 ~ 16 : 위치 · 속도 · 가감속 · 기다림 → DI4 켜면 출발)
   X 드라이브도 절대 이동 (AM_Init 이동 1, 12/25) → 칠판 위치에서 밀린 바퀴 보정 (fram_add, 보통 0) 만 빼서 보냄
   pulse = 코드 방향 (x2 쪽 = +). 먼저 AM_Init(id). 긴급정지 · 알람이면 안 움직임 */
int x_move(uint8_t id, int32_t pulse, int percent)
{
    uint32_t raw;                                           /* 보낼 32비트 → 두 칸으로 : 아래 칸 먼저 (AIM) */
    int32_t now, board = 0;                                 /* 드라이브 숫자 : 지금 읽은 것 · 칠판에 적힌 것 */
    int32_t turn = 0;                                       /* 드라이브 숫자가 큰 만큼 : 0 또는 한 바퀴 (12/25) */

    last_speed[id] = percent;                               /* 다시 보낼 때 같은 속도 (AM_Arrive) */
    if (Motor_Stop()) return 0;                             /* 문 2 : 긴급정지 · 알람이면 안 움직임 (status.c) */
    if (write_regs(id, H03_09, 1, 0) == 0) return 0;        /* 출발 신호 끔 */
    osDelay(10);                                            /* 꺼진 시간 넉넉히 (12/14 : 짧으면 드라이브가 0 → 1 을 놓쳐 출발 안 함) */

    /* 드라이브는 출발할 때 자기 숫자를 믿고 감 → 바로 앞에서 숫자를 읽어, 한 바퀴 크면 목표도 한 바퀴 크게 보냄 (12/25)
       원점 = 0, 그 앞은 늘 + 라서 드라이브에 - 는 절대 안 보냄 (벽 쪽으로 더 가지 않음, 12/25 사용자) */
    if (AM_ReadReg(id, H0B_07, &now, 2, MOTOR_RETRY, Y_RX_MS) == 0) return 0;
    if (id == 3) { turn = -A_X.fram_add;  board = A_X.pos - A_X.fram_add; }
    if (id == 6) { turn = -B_X.fram_add;  board = B_X.pos - B_X.fram_add; }
    if (id == 3 || id == 6) pulse = pulse;                  /* 바로 달린 모터 (x1 · x2) : 그대로 (12/25 : x1 이 반대로 가서 뒤집음. 다시 거꾸로면 if (id == 3) pulse = -pulse;) */
    if (now - board > X_PULSE_REV / 2) turn = X_PULSE_REV;  /* 방금 한 바퀴 커짐 */
    if (now - board < -X_PULSE_REV / 2) turn = 0;           /* 방금 제자리로 돌아옴 */
    if (pulse < 0 && (state.now == 'W' || state.now == 'R' || state.now == 'M')) pulse = 0;   /* 원점보다 뒤로는 안 감 (원점 중 'H' 는 0 이 아직 안 정해져서 빼 둠) */
    raw = (uint32_t)(pulse + turn);

    if (write_regs(id, H11_12, 5,
            (uint16_t)raw,
            (uint16_t)(raw >> 16),
            speed_rpm(percent),
            accdec_ms(id),
            AM_WAIT_MS) == 0) return 0;
    if (Motor_Stop()) return 0;                             /* 보내는 사이 긴급정지 · 알람이 걸렸으면 출발 안 함 (12/23) */
    return write_regs(id, H03_09, 1, 1);                    /* 출발 (0 → 1) */
}

/* Y 이동 (1 A-Y · 4 B-Y, 11/29. 틸트 2 · 5 는 TL57 = t_motor TM_Move, 12/02) : pulse 자리로 (원점 0 기준, mm 는 Y_MM). 보냈으면 1
   Y 드라이브는 절대 이동 → 칠판 위치에서 켤 때 더한 FRAM 높이 (fram_add) 만 빼서 보냄
   pulse = 코드 방향 (위 = +). 먼저 AM_Init(id). 긴급정지 · 알람이면 안 움직임 */
int y_move(uint8_t id, int32_t pulse, int percent)
{
    uint32_t raw;                                           /* 보낼 32비트 → 두 칸으로 : 아래 칸 먼저 (AIM) */

    if ((id == 1 || id == 4) && pulse > Y_MM(Y_MAX_MM)) return 0;   /* 천장 (Y_MAX_MM) 넘는 목표 = 안 감 (12/18) */
    last_speed[id] = percent;                              /* 다시 보낼 때 같은 속도 (AM_Arrive) */
    if (id == 1) pulse = pulse - A_Y.fram_add;              /* 칠판 위치 → 드라이브 위치 (켤 때 FRAM Y 높이 뺌, 틸트는 안 뺌) */
    if (id == 4) pulse = pulse - B_Y.fram_add;
    if (id == 1 || id == 4) pulse = pulse;                  /* 바로 달린 모터 (y1 · y2) : 그대로 (12/25 : 위로가 아래로 가서 뒤집음. 다시 거꾸로면 -pulse, AM_Jog · AM_Read · AM_Init FRAM 줄도 같이) */
//    if (id == 2 || id == 5) pulse = pulse;                  /* 바로 달린 모터 (t1 · t2) : 그대로 */
    raw = (uint32_t)pulse;

    if (Motor_Stop()) return 0;                             /* 문 2 : 긴급정지 · 알람이면 안 움직임 (status.c) */
    if (write_regs(id, H03_09, 1, 0) == 0) return 0;        /* 출발 신호 끔 */
    if (write_regs(id, H11_12, 5,
            (uint16_t)raw,
            (uint16_t)(raw >> 16),
            speed_rpm(percent),
            accdec_ms(id),
            AM_WAIT_MS) == 0) return 0;
    osDelay(10);                                            /* 꺼진 시간 넉넉히 (12/14 : 짧으면 드라이브가 0 → 1 을 놓쳐 출발 안 함) */
    if (Motor_Stop()) return 0;                             /* 보내는 사이 긴급정지 · 알람이 걸렸으면 출발 안 함 (12/23) */
    return write_regs(id, H03_09, 1, 1);                    /* 출발 (0 → 1) */
}

/* X 원점 출발 (3 · 6, 안 기다림, 11/29) : 속도 · 토크 → H05_30 = 4. 벽 닿으면 드라이브가 오프셋 (H05_36, 벽에서 20mm) 만큼 떨어져 멈춤
   끝은 home_end 로 물음 (기다림 · 60초 제한은 부르는 쪽 run.c). 보냈으면 1 */
int x_home(uint8_t id)
{
    write_regs(id, H05_32, 1, AM_HOME_HI_RPM);              /* 즉시 바뀌는 것만 (Enable OFF 항목은 AM_Init) */
    write_regs(id, H05_33, 1, X_HOME_RPM);                  /* 벽 원점은 끝까지 이 속도 (X 만 따로, 12/25) */
    write_regs(id, H05_58, 1, X_HOME_TORQUE);              /* 벽 닿음 토크 (X 만 낮게, 12/14) */
    write_regs(id, H08_02, 1, X_HOME_GAIN);                 /* 원점 동안만 게인 낮춤 = 안 떨리게 (끝나면 home_end 가 X_GAIN 으로, 12/25) */

    if (Motor_Stop()) return 0;                             /* 긴급정지 · 알람이면 원점도 출발 안 함 (12/25) */
    if (id == 3) A_X.known = 0;                             /* 0 을 새로 잡을 때까지 X 자리 모름 */
    if (id == 6) B_X.known = 0;
    if (write_regs(id, H05_30, 1, 4) == 0) return 0;        /* 4 = 원점 출발 (못 보내면 바로 실패) */
    osDelay(AM_HOME_ACC_MS);                                /* 이전 원점완료 신호 꺼질 시간 */
    return 1;
}

/* Y 원점 출발 (1 · 4, 안 기다림, 11/29) : x_home 과 순서 같음. 센서 (DI2) 로 찾아서 토크 값 없음 (12/25). 보냈으면 1 */
int y_home(uint8_t id)
{
    write_regs(id, H05_32, 1, AM_HOME_HI_RPM);              /* 즉시 바뀌는 것만 (Enable OFF 항목은 AM_Init) */
    write_regs(id, H05_33, 1, AM_HOME_LO_RPM);

    if (Motor_Stop()) return 0;                             /* 긴급정지 · 알람이면 원점도 출발 안 함 (12/25) */
    if (write_regs(id, H05_30, 1, 4) == 0) return 0;  /* 4 = 원점 출발 (못 보내면 바로 실패) */
    osDelay(AM_HOME_ACC_MS);                                /* 이전 원점완료 신호 꺼질 시간 */
    return 1;
}

/* 원점 끝났나 (X · Y 같이 씀, 한 번 물음) : 벽 닿음 (DO2) → AM_ACC_DEC_MS 기다림 → 멈춤 (COIN) → 그 자리 0 잡고 1 / 아직 0
   X 는 벽에서 20mm 떨어진 자리 · Y 는 센서 자리에서 멈춤. 기다린 뒤 다시 읽어 COIN 을 믿음 (11/26 판, 11/30 DO17 시험 뒤 되돌림) */
int home_end(uint8_t id)
{
    int32_t state;                                                      /* DO 상태 H0B_05 : 1 = COIN (도착) · 2 = 원점 닿음 */

    if (AM_ReadReg(id, H0B_05, &state, 1, MOTOR_RETRY, Y_RX_MS) == 0) return 0;
    if ((state & 2) == 0) return 0;                                     /* 아직 안 닿음 */
    osDelay(AM_ACC_DEC_MS);                                             /* 닿음 → 멈출 때까지 */
    if (AM_ReadReg(id, H0B_05, &state, 1, MOTOR_RETRY, Y_RX_MS) == 0) return 0;
    if ((state & 1) == 0) return 0;                                     /* 아직 안 멈춤 (COIN 꺼짐) */
    if (write_regs(id, H05_30, 1, 6) == 0) return 0;                    /* 지금 자리 = 0 */
    if ((id == 3 || id == 6) && write_regs(id, H08_02, 1, X_GAIN) == 0) return 0;   /* X : 게인을 주행 값으로 (못 보내면 다음에 또, 12/25) */
    if (id == 3 || id == 6) osDelay(2 * MOTOR_MS);                      /* X : 새 0 이 칠판에 한 번 적힌 뒤부터 믿음 */
    if (id == 1) { A_Y.fram_add = 0;  A_Y.known = 1; }                  /* 진짜 0 을 잡음 → 더할 FRAM 높이 없앰 · 칠판 위치 진짜 */
    if (id == 3) { A_X.fram_add = 0;  A_X.known = 1; }                  /* X : 밀린 바퀴 보정도 없앰 (12/25) */
    if (id == 4) { B_Y.fram_add = 0;  B_Y.known = 1; }
    if (id == 6) { B_X.fram_add = 0;  B_X.known = 1; }
    return 1;
}

/* 멈춤 : 이동 · 원점 · JOG 따로 다 보냄 (하나 실패해도 나머지는 세움) */
int AM_Stop(uint8_t id)
{
    int a = write_regs(id, H03_09, 1, 0);  /* 1. 이동 멈춤 */
    int b = write_regs(id, H05_30, 1, 0); /* 2. 원점 멈춤 */
    int c = AM_Jog(id, 0, 0);                   /* 3. JOG 멈춤 (DI8 · DI9 끔, 11/26 : 전엔 stop · E_S 해도 JOG 는 계속 감) */
    return a && b && c;
}
/* 비상정지 DI5 켜기 · 끄기 : AIM 4대 따로 다 보냄 (하나 실패해도 나머지는 보냄), 다 되면 1 */
int AM_EStop(int on)
{
    int ok = 1;

    for (uint8_t id = 1; id <= Dual_ID; id++) {
        if (id == 2 || id == 5) continue;                   /* 틸트 = TL57 (t_motor, 12/02) */
        if (write_regs(id, H03_11, 1, on) == 0) ok = 0;
    }
    return ok;
}

/* 수동 JOG (DI 기능 18 JOG_CMD+ · 19 JOG_CMD-, 속도 H06_04) : 켜 있는 동안 감, 끄면 섬
   dir +1 = 코드 + 쪽 (Y 위 · x2 쪽) / -1 = 반대 / 0 = 멈춤 (따로 다 보냄). 틸트는 TM_Jog */
int AM_Jog(uint8_t id, int dir, int percent)
{
    /* 멈춤 */
    if (dir == 0) {
        int a = write_regs(id, H03_17, 1, 0);      /* JOG+ 끔 */
        int b = write_regs(id, H03_19, 1, 0);      /* JOG- 끔 */
        return a && b;
    }
    if (Motor_Stop()) return 0;                     /* 문 2 : 긴급정지 · 알람이면 안 움직임 */

    if (id == 1 || id == 4) dir = dir;              /* 바로 달린 모터 (y1 · y2) : 그대로 (x_move · y_move 와 같은 줄, 12/25 뒤집음) */
    if (id == 3 || id == 6) dir = dir;              /* 바로 달린 모터 (x1 · x2) : 그대로 (x1 12/25) */

    if (write_regs(id, H06_04, 1, speed_rpm(percent)) == 0) return 0;   /* 속도 */
    if (dir == 1) return write_regs(id, H03_17, 1, 1);     /* + 로 (JOG+) */
    return write_regs(id, H03_19, 1, 1);                    /* - 로 (JOG-) */
}

/* id 가 pulse 자리에 도착할 때까지 기다림 (최대 MOVE_MS) : 도착 1 / 못 감 · 긴급정지 · 알람 0 (알람은 run.c 가 A_06)
   선에 묻지 않고 칠판 (Bus_Task 가 MOTOR_MS 마다 적음) 만 봄 (11/17 B1) */
int AM_Arrive(uint8_t id, int32_t pulse)
{
    uint32_t start = osKernelGetTickCount();
    int32_t now;                                                        /* 지금 위치 (칠판) */
    int32_t last = 2000000000;                                          /* 앞 바퀴 칠판 위치 (처음 = 없음 → 첫 바퀴는 한 번 더 봄) */
    int still = 0;                                                      /* 연달아 안 움직인 바퀴 수 */
    int kick = 0;                                                       /* 이동 명령 다시 보낸 횟수 (최대 3번, 12/15) */
    uint32_t kick_t = start;                                            /* 마지막으로 보낸 시각 (그 뒤 1초 안 움직이면 또) */

    for (;;) {
        now = A_Y.pos;                                                  /* 틸트 도착은 TM_Arrive */
        if (id == 3) now = A_X.pos;
        if (id == 4) now = B_Y.pos;
        if (id == 6) now = B_X.pos;
        if (abs(now - pulse) < 100 && abs(now - last) < 20) return 1;   /* 10mm 안 + 칠판 한 바퀴 동안 2mm 미만 움직임 = 멈춤까지 (12/14 : 감속 중 다음 명령이 무시돼 06. 5 는 벽 누름 떨림에 안 끝나 20) */

        still++;
        if (abs(now - last) >= 10) still = 0;
        if (kick < 3 && osKernelGetTickCount() - kick_t > 1000 && still >= 5) {   /* 1초 지났는데 목표 밖에 서 있음 → 이동을 다시 보냄 (12/14 출발 신호 놓침 · 12/25 X 가 한 바퀴 틀린 자리에 섬) */
            kick++;
            Log_Debug(LOG_RETRIG, id, (long)now);                       /*    로그 : 몇 번 · 어디서 */
            if (id == 3 || id == 6) x_move(id, pulse, last_speed[id]);  /*    이동 명령 처음부터 다시 : X · Y 둘 다 같은 목표 (절대, 12/25) */
            else y_move(id, pulse, last_speed[id]);
            kick_t = osKernelGetTickCount();
        }
        last = now;                                                     /* 이번 칠판 값 (다음 바퀴와 비교) */
        if (osKernelGetTickCount() - start > MOVE_MS) return 0;         /* MOVE_MS 넘음 */
        if (Motor_Stop()) return 0;                                     /* 긴급정지 · 알람 */
        osThreadFlagsWait(BOARD_NEW, osFlagsWaitAny, 2 * MOTOR_MS);   /* 칠판 새로 적힐 때까지 (Bus_Task 초인종) */
    }
}

/* (Bus_Task) 모터 한 대 → 칠판 : 한 번씩만 (MOTOR_WAIT_MS). 받으면 1
   ① 위치 H0B_07 → pos. 못 받으면 칠판 그대로 + miss 올림 (다음 바퀴에 다시)
      X (3 · 6) 는 H0B_02 부터 6칸 한 번에 : 토크 + 위치 (AIM 은 없는 번호 0B04 · 0B06 을 건너뛰고 이어 보냄, 매뉴얼 69쪽)
   ② 고장 코드 H0B_34 : 대마다 약 1초에 한 번, 6대가 같은 바퀴에 몰리지 않게 2바퀴씩 어긋나게 */
int AM_Read(uint8_t id)
{
    static int32_t x_last[Dual_ID + 1];     /* X : 앞 바퀴 드라이브 숫자 */
    static uint32_t x_time[Dual_ID + 1];    /* X : 앞 바퀴에 읽은 시각 */
    static int x_rpm[Dual_ID + 1];          /* X : 앞 바퀴 속도 rpm */
    static int x_ok[Dual_ID + 1];           /* X : 1 = 앞 바퀴엔 숫자와 속도가 맞았음 */
    static int x_dir[Dual_ID + 1] = {1, 1, 1, 1, 1, 1, 1};   /* X : 속도 + 가 숫자 + 면 1 · 반대면 -1 (움직일 때 저절로 앎) */
    uint32_t time = 0;          /* X : 읽은 시각 */
    int32_t step, real;         /* X : 숫자가 움직인 만큼 · 진짜 간 만큼 */
    int rpm = 0, turn;          /* X : 지금 속도 · 틀린 만큼 (+ - 한 바퀴) */
    static uint32_t round;      /* 칠판 바퀴 수 (모터 1 을 읽을 때 하나 올림) */
    int32_t pulse = 0;          /* 위치 펄스 */
    int32_t code = -1;          /* 고장 코드 (-1 = 이번엔 안 물음) */
    int16_t torque = 0;         /* 토크 (X 만) */
    int ok;                     /* 1 = 위치 받음 */

    if (id == 1) round++;
    if (id == 3 || id == 6) {                                               /* ① X : 토크 · DI · DO · 위치 한 번에 (11/26) */
        uint16_t w[7] = {0};                                                /*    0B00 속도 · 0B02 토크 · 0B03 DI 2칸 · 0B05 DO · 0B07 위치 2칸 */
        ok = MB_Read(id, 0x0B00, 7, w, 1, MOTOR_WAIT_MS);
        time = osKernelGetTickCount();
        rpm = (int16_t)w[0];
        torque = (int16_t)w[1];
        pulse = (int32_t)(((uint32_t)w[6] << 16) | w[5]);                   /*    위치 : 아래 칸 먼저 (AIM) */
    }
    else ok = AM_ReadReg(id, H0B_07, &pulse, 2, 1, MOTOR_WAIT_MS);         /* ① Y : 위치만 (매 바퀴. 틸트는 TM_Read, 12/02) */
    if (id == 1 || id == 4) pulse = pulse;                  /* 바로 달린 모터 (y1 · y2) : 그대로 (x_move · y_move 와 같은 줄, 12/25 뒤집음) */
    if (id == 3 || id == 6) pulse = pulse;                  /* 바로 달린 모터 (x1 · x2) : 그대로 (x1 12/25) */
    if (ok && round % (1000 / MOTOR_MS) == (uint32_t)id * 2)              /* ② 고장 코드 : 약 1초에 한 번 */
        if (AM_ReadReg(id, H0B_34, &code, 1, 1, MOTOR_WAIT_MS) == 0) code = -1;   /* 못 받으면 그대로 (1초 뒤 다시) */

    if (ok == 0) {                                          /* 못 받음 : 놓친 횟수 + 3번 연달아면 꺼짐 → 위치 잃음 (FRAM 안 덮어씀) */
        if (id == 1) { A_Y.miss++;     if (A_Y.miss >= MOTOR_MISS) A_Y.known = 0; }
        if (id == 3) { A_X.miss++;    if (A_X.miss >= MOTOR_MISS) A_X.known = 0; }
        if (id == 4) { B_Y.miss++;     if (B_Y.miss >= MOTOR_MISS) B_Y.known = 0; }
        if (id == 6) { B_X.miss++;     if (B_X.miss >= MOTOR_MISS) B_X.known = 0; }
        return 0;
    }

    /* X 숫자가 한 바퀴 (69mm) 틀렸다 맞았다 함 (12/25, 엔코더 바퀴 수 H0B_70 이 그럼) → 진짜 간 거리 (속도 × 시간) 와 비교해서 한 바퀴 다르면 그만큼 뺌 */
    if (id == 3 || id == 6) {
        step = pulse - x_last[id];                                                                          /*    숫자가 움직인 만큼 */
        real = (x_rpm[id] + rpm) / 2 * X_PULSE_REV / 60 * (int32_t)(time - x_time[id]) / 1000 * x_dir[id];   /*    진짜 간 만큼 */
        if (abs(step) > 100 && abs(step) < 250 && abs(step + real) < 60) { x_dir[id] = -x_dir[id];  real = -real; }   /*    크기는 같고 방향만 반대 = 속도 부호가 반대인 모터 */
        turn = 0;
        if (step - real > X_PULSE_REV / 2) turn = X_PULSE_REV;                                              /*    숫자가 + 로 한 바퀴 더 감 */
        if (step - real < -X_PULSE_REV / 2) turn = -X_PULSE_REV;                                            /*    숫자가 - 로 한 바퀴 더 감 */
        if (id == 3 && A_X.known == 0) turn = 0;                                                            /*    원점 전 · 원점 중 = 안 고침 */
        if (id == 6 && B_X.known == 0) turn = 0;
        if (x_ok[id] == 0) turn = 0;                                                                        /*    앞 바퀴에 숫자와 속도가 안 맞았음 = 못 믿음 */
        if (turn) {
            /* 원점 = 0, 그 앞은 늘 + (12/25 사용자) : 숫자는 맞거나 한 바퀴 크거나 둘 중 하나 → 빼는 것도 0 아니면 한 바퀴뿐 (쌓이지 않음) */
            if (id == 3 && turn > 0) A_X.fram_add = -X_PULSE_REV;                                           /*    한 바퀴 커짐 → 한 바퀴 뺌 */
            if (id == 3 && turn < 0) A_X.fram_add = 0;                                                      /*    제자리로 돌아옴 → 안 뺌 */
            if (id == 6 && turn > 0) B_X.fram_add = -X_PULSE_REV;
            if (id == 6 && turn < 0) B_X.fram_add = 0;
            Log_Debug(LOG_X_JUMP, id, (long)x_last[id], (long)pulse);
        }
        x_ok[id] = 0;
        if (abs(step - real - turn) < 200) x_ok[id] = 1;
        x_last[id] = pulse;
        x_time[id] = time;
        x_rpm[id] = rpm;
    }
    /* 받음 : 위치 (Y 는 켤 때 FRAM 높이를 더함 · X 는 밀린 바퀴를 뺌, 보통 0) · 놓친 횟수 0 · 토크 (X) */
    if (id == 1) { A_Y.pos = pulse + A_Y.fram_add;  A_Y.miss = 0; }
    if (id == 3) { A_X.pos = pulse + A_X.fram_add;  A_X.miss = 0;  A_X.torque = torque; }
    if (id == 4) { B_Y.pos = pulse + B_Y.fram_add;  B_Y.miss = 0; }
    if (id == 6) { B_X.pos = pulse + B_X.fram_add;  B_X.miss = 0;  B_X.torque = torque; }

    if (code >= 0) {                                        /* 이번에 물은 고장 코드 */
        if (id == 1) A_Y.alarm = (uint16_t)code;
        if (id == 3) A_X.alarm = (uint16_t)code;
        if (id == 4) B_Y.alarm = (uint16_t)code;
        if (id == 6) B_X.alarm = (uint16_t)code;
    }
    return 1;
}
/* 드라이브 알람 리셋 (HMI RESET · 켤 때) : DI 전부 0 (서보 꺼짐) → 0.2초 → 알람 리셋 (12/25). 끝나면 서보는 꺼진 채
   → 부른 쪽이 바로 AM_Init 으로 등록한 값을 다시 넣고 서보를 켬. AIM 4대 따로 다 보냄, 다 되면 1 (틸트는 TM_AlarmReset) */
int AM_AlarmReset(void)
{
    int ok = 1;

    for (uint8_t id = 1; id <= Dual_ID; id++) {
        if (id == 2 || id == 5) continue;                   /* 틸트 = TL57 (t_motor, 12/02) */
        if (write_regs(id, H03_02, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0) == 0) ok = 0;   /* 1. DI1 ~ DI5 비움 = 서보 꺼짐 · 출발 신호 꺼짐 */
    }
    osDelay(200);                                           /* 2. 서보가 다 꺼질 때까지 (H02_10 공장 150ms) */
    for (uint8_t id = 1; id <= Dual_ID; id++) {
        if (id == 2 || id == 5) continue;
        if (write_regs(id, H0D_01, 1, 1) == 0) ok = 0;      /* 3. 알람 리셋 (서보가 꺼져 있어야 먹음, 매뉴얼 58쪽) */
    }
    return ok;
}
/* id 확인 + DI + 이동 + 토크 HOME 설정 + 서보 켜기. id = 드라이브 주소 1 ~ 6 (듀얼)
   Y (1 · 4) 는 끝에 FRAM 높이로 칠판을 맞춤 (11/27) : 드라이브가 꺼졌다 켜지면 위치 · 1바퀴 펄스가 바뀌니 init 뒤가 맞는 때 */
int AM_Init(uint8_t id)
{
    int ok;                                                 /* 1 = 설정 · 서보 켜기 다 됨 */
    int a_y, b_y;                                           /* FRAM Y 높이 mm (A · B) */
    int32_t now;                                            /* 지금 드라이브 위치 (펄스) */
    int32_t pulse_rev = Y_PULSE_REV;                        /* [현장] 모터마다 설정 (옛 설정표 ax[], 12/02) : 아래 기본 = Y (1 · 4) */
    int move_type = 1;                                      /*        이동 : 1 절대 · 0 상대 */
    int home_mode = Y_HOME_MODE;                            /*        원점 : Y 는 a_motor.h Y_HOME_MODE (0 센서 · 10 아래 벽 토크, 드라이브 + = 아래) */
    int32_t offset = -Y_MM(20);                              /*        원점 = 닿은 자리 그대로 (12/14 사용자 : 오프셋 0. 떼려면 mm 숫자만, 드라이브 −) */
    int di1 = 1, di2 = 31;                                  /* [현장] DI1 · DI2 기능 (1 서보 켜기 · 31 원점 센서) : Y 는 센서 선이 DI2 에 꽂혀 있어 서로 바꿈 (12/25) */
    uint16_t servo_on = H03_03;                             /*        서보 켜는 칸 = 서보 켜기 (1) 를 넣은 DI 의 논리 */

    int home_acc = AM_HOME_ACC_MS;                          /*        원점 가감속 ms : Y 500 · X 는 X_HOME_ACC_MS (12/25) */

    if (id == 3 || id == 6) { di1 = 31; di2 = 1; servo_on = H03_05; }   /* X : DI1 센서 자리 (안 씀) · DI2 서보 켜기 (전과 같음) */
    if (id == 3 || id == 6) home_acc = X_HOME_ACC_MS;       /* X : 천천히 출발 (흔들림을 벽으로 착각하지 않게) */
    if (id == 3) { pulse_rev = X_PULSE_REV; move_type = 1; home_mode = 11; offset = X_MM(0); }     /* A_X : 절대 이동. [현장] 벽에 닿은 자리 = 0 (12/25 사용자). FP X 는 다 여기서 잰 mm : 입고 (FP 1_1) 0 = MI 때 벽에 닿음. 원점 방향 11 은 이동 · JOG 방향 줄과 따로 (H02_02 를 안 따름, 11/25). 원점이 먼 벽으로 가면 10. 떼려면 원점 11 = 오프셋 + */
    if (id == 6) { pulse_rev = X_PULSE_REV; move_type = 1; home_mode = 10; offset = -X_MM(0); }    /* B_X : 절대 이동 · 벽 = 0 (A_X 와 같게). 드라이브 + = 먼 벽 쪽. 떼려면 원점 10 = 오프셋 − */

    if (check_id(id) == 0) return 0;
    if ((id == 3 || id == 6) && write_regs(id, H07_09, 2, X_TORQUE_MAX, X_TORQUE_MAX) == 0) return 0;   /* X 만 힘 제한 (+ · - 같은 값, 11/26) */
    if ((id == 3 || id == 6) && write_regs(id, H08_02, 1, X_GAIN) == 0) return 0;   /* X 만 주행 게인 (원점 중에 멈췄다 RESET 해도 돌아오게, 12/25) */
    /* 1. 전부 0 (X · Y 같음, 12/25) → 2. 등록한 값 → 3. 서보 켜기 */
    ok = write_regs(id, H03_02, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)   /* DI1 ~ DI5 = 0 (서보 꺼짐) */
        && write_regs(id, H03_16, 4, 0, 0, 0, 0)        /* DI8 · DI9 = 0 */
        && write_regs(id, H04_00, 4, 0, 0, 0, 0)        /* DO1 · DO2 = 0 */
        && write_regs(id, H03_02, 10,
            di1, 0,                                     /* DI1 : Y 서보 켜기 (맨 끝에 켬) · X 센서 자리 */
            di2, 0,                                     /* DI2 : Y 원점 센서 · X 서보 켜기 (맨 끝에 켬) */
            32, 0,                                      /* DI3 원점 시작 */
            28, 0,                                      /* DI4 위치 이동 출발 */
            34, 0)                                      /* DI5 비상정지 */
        && write_regs(id, H03_16, 4, 18, 0, 19, 0)  /* DI8 = JOG+ · DI9 = JOG- (끈 채로) */
        && write_regs(id, H04_00, 2, 5, 0)              /* DO1 = COIN (도착) */
        && write_regs(id, H04_02, 2, 16, 0)             /* DO2 = 원점 닿음 (16 Home_Attain. 11/30 : 17 ElecHomeAttain 은 벽 원점 (H05_30 = 4) 에서 안 켜져 되돌림) */
        && write_regs(id, H05_21, 1, AM_DONE_GAP)
        && write_regs(id, H02_00, 1, 1)
        && write_regs(id, H05_00, 1, 2)
        && write_regs(id, H05_09, 2, pulse_rev, pulse_rev >> 16)   /* 1바퀴 펄스 (32bit : 아래 16 → 위 16) */
        && write_regs(id, H11_00, 3, 0, 1, 0)
        && write_regs(id, H11_04, 1, move_type)             /* Enable OFF 에서만 변경 (서보 켜기 전) */
        && write_regs(id, H05_31, 1, home_mode)             /* Enable OFF 에서만 변경 (서보 켜기 전) */
        && (write_regs(id, H05_34, 1, home_acc) || write_regs(id, H05_34, 1, AM_HOME_ACC_MS))   /* 큰 값을 드라이브가 안 받으면 전 값 500 으로 (원점이 막히지 않게) */
        && write_regs(id, H05_35, 1, AM_HOME_TIMEOUT_MS)
        && write_regs(id, H05_36, 2, offset, offset >> 16)  /* 32bit : 아래 16 → 위 16 */
        && write_regs(id, servo_on, 1, 1);                  /* 서보 켜기 (Y = DI1 · X = DI2) */
    if (ok == 0) return 0;

    /* Y : FRAM 높이를 믿음 (브레이크라 꺼져도 안 움직임) → 칠판이 FRAM 높이가 되게 → 이제부터 FRAM 에 적음 */
    if (id == 1 && A_Y.known) return 1;                     /*     RESET 으로 다시 넣을 때 : 이미 높이를 앎 → 칠판 그대로 (12/25) */
    if (id == 4 && B_Y.known) return 1;
    if ((id == 1 || id == 4) && FRAM_YRead(&a_y, &b_y)) {
        if (AM_ReadReg(id, H0B_07, &now, 2, MOTOR_RETRY, Y_RX_MS) == 0) return 0;   /* 지금 드라이브 위치 (1바퀴 펄스 바꾼 뒤) */
        if (id == 1) { A_Y.fram_add = Y_MM(a_y) - now;  A_Y.known = 1; }   /* 칠판 = 드라이브 + 이것 = FRAM 높이 (12/25 Y 방향 뒤집음 : + now → - now) */
        if (id == 4) { B_Y.fram_add = Y_MM(b_y) - now;  B_Y.known = 1; }
    }
    return 1;
}
///////////////////////////EEPROM///////////////////////////////////////////
/* STM UART2 속도 (Bus_Task 가 켤 때만). 남이 글 보내는 중에 바꾸지 않게 열쇠 쥐고 (12/11) */
static void uart_speed(uint32_t baud)
{
    if (osMutexAcquire(Uart2LockHandle, LOCK_WAIT_MS) == osOK) {
        HAL_UART_DeInit(&huart2);
        huart2.Init.BaudRate = baud;
        HAL_RS485Ex_Init(&huart2, UART_DE_POLARITY_HIGH, 0, 0);
        osMutexRelease(Uart2LockHandle);
    }
}

/* AIM 4대 (1 · 3 · 4 · 6) 속도 57600 → 115200 (Bus_Task 가 켤 때 한 번, 12/03). 다 되면 1
   ioc 가 57600 이든 115200 이든 됨 : 먼저 115200 으로 1번이 대답하면 이미 바뀐 것 → 바로 끝 */
int AM_BaudInit(void)
{
    int ok = 1;

    uart_speed(AM_BAUD);                                    /* 0. 115200 으로 1번이 대답하면 이미 바뀜 → 끝 */
    if (check_id(1)) return 1;

    uart_speed(OLD_BAUD);                                   /* 1. 보드 57600 */
    for (uint8_t id = 1; id <= Dual_ID; id++) {
        if (id == 2 || id == 5) continue;                   /*    틸트 (TL57) 는 딥 스위치 */
        if (write_regs(id, H0C_13, 1, 1) == 0) ok = 0;      /* 2. 통신으로 쓴 값 EEPROM 저장 켬 (먼저) */
        write_regs(id, H0C_02, 1, BAUD_CODE);               /* 3. 115200 (바로 바뀜 → 대답 못 받아도 됨) */
    }
    osDelay(SAVE_WAIT);
    uart_speed(AM_BAUD);                                    /* 4. 보드 115200 */
    for (uint8_t id = 1; id <= Dual_ID; id++) {
        if (id == 2 || id == 5) continue;
        write_regs(id, H0C_13, 1, 0);                       /* 5. EEPROM 저장 끔 (이동마다 EEPROM 닳지 않게) */
        if (check_id(id) == 0) ok = 0;                      /* 6. 115200 으로 대답하나 */
    }
    return ok;
}
