#ifndef INC_A_MOTOR_H_
#define INC_A_MOTOR_H_

#include "main.h"
#include "usart.h"      /* MOTOR (칠판 한 칸) */

/* H05_09 모터 1바퀴 펄스 (AM_Init 이 축마다 씀) : Y · X 는 1mm = 딱 10펄스가 되게 (11/25 잰 값) */
#define Y_PULSE_REV        377      /* [현장] Y (1 · 4) : 12/18 렉 단 간격 실제 510 = 칠판 433 (320 일 때) → 320 × 510 ÷ 433 = 377 (값 키우면 덜 감, 칠판 mm = 실제 mm) */
#define X_PULSE_REV        690     /* [현장] X (3 · 6) : 12/14 렉 가운데 기둥 맞춤 1121 일 때 칠판 3093 = 실제 1903 → 1121 × 1903 ÷ 3093 = 690 (값 키우면 덜 감, x1 · x2 같음, 1mm = 10펄스) */
/* 이동 방식 · 원점 방향 · 오프셋 = a_motor.c AM_Init 맨 위 (모터마다 if 한 줄, 12/02) */
#define Y_MM(mm)           ((mm) * 10)    /* Y mm → 펄스 (1mm = 10펄스, 위 = +) */
#define X_MM(mm)           ((mm) * 10)    /* X mm → 펄스 (1mm = 10펄스, x2 쪽이 +) */
#define Y_MAX_MM           2060           /* [현장] Y (1 · 4) 가 넘으면 안 되는 높이 mm (12/18 : 천장. 옛 칠판 1750 (320) = 실제 2060. y_move 가 넘는 목표는 안 보냄 → 알람 06) */

/* X 힘 제한 · 부딪힘 (11/26) : X 는 무게가 없어 주로 부딪히는 축 → 드라이브가 이 힘 이상 못 밀게 + 칠판 토크로 알아챔 */
#define X_TORQUE_MAX       1000     /* [현장] H07_09 · H07_10 (0.1%) : X 가 밀 수 있는 최대 힘 (1000 = 100% = 정격, 매뉴얼 47쪽). 1200 → 1000 (12/25) : 정격을 오래 넘기면 ER.620 과부하 (78쪽) */
#define X_TORQUE_HIT       (X_TORQUE_MAX * 9 / 10)   /* 칠판 토크가 이걸 넘으면 "부딪힘" (alarm.c x_hit → 알람 02) */


/* AIM 드라이브 6대 (듀얼 11/23) : 1 A-Y · 2 A-틸트 · 3 A-X · 4 B-Y · 5 B-틸트 · 6 B-X */
#define Dual_ID             6       /* 드라이브 수 = 마지막 주소 (표 · 칠판은 0 ~ 6 의 7칸, 0 안 씀) */
#define AM_ID               1       /* threeD 에서 온 Y 동작 (run.c MI · MO · PO · HMI JOG) 이 쓰는 A 의 Y */
#define AM_BAUD             115200
#define AM_MAX_RPM          3000

/* 이동 (X · Y 다 절대, 12/25, H11_15 = 0 ↔ 1000rpm 까지 가감속 ms, 매뉴얼 62쪽)
   PC FP 12 셋째 숫자 (accdec_y) 가 있으면 그 값 · 0 이면 이 값 (a_motor.c accdec_ms). 원점 끝 기다림 (home_end) 도 이 값 */
#define AM_ACC_DEC_MS       300    /* [현장] 기본 가감속 ms (0 ↔ 1000rpm 걸리는 시간 : 작을수록 급하게 출발 · 정지. 12/25 : 450 → 300, 어제 값). X 만 늦추려면 PC FP 12 첫째 숫자 */
#define AM_WAIT_MS          0
#define AM_DONE_GAP         10

/* Reverse mechanical torque home */
#define AM_HOME_HI_RPM      200     /* H05_32 */
#define AM_HOME_LO_RPM      100     /* H05_33 : [현장] Y (1 · 4) 센서 근처 느린 속도 (0 ~ 100). X 는 아래 X_HOME_RPM (12/25) */
#define AM_HOME_ACC_MS      500     /* H05_34 : [현장] 원점 출발 가속. 짧으면 (50) 출발 토크가 튀어 가짜 닿음 (11/25 X) */
#define X_HOME_RPM          150     /* [현장] X (3 · 6) 원점 속도 H05_33 (0 ~ 100, 매뉴얼 최대 100). 어제 (12/24) 쭉 가던 값 = 속도 100 · 가감속 500 · 토크 450 */
#define X_HOME_ACC_MS       500     /* [현장] X (3 · 6) 원점 가감속 H05_34 (0 ↔ 1000rpm ms, 12/25) : 클수록 부드럽게 출발 = 덜 흔들림. 100rpm 이면 500 → 0.05초 · 2000 → 0.2초. 출발이 튀면 올림. Y 는 위 500 그대로 (길면 센서를 더 지나침) */
#define X_HOME_GAIN         40      /* [현장] X (3 · 6) 원점 때 위치 게인 H08_02 (12/25) : 원점 중에 떨려서 낮춤 (사수 값). 아직 떨리면 40 */
#define X_GAIN              40      /* [현장] X (3 · 6) 주행 때 위치 게인 H08_02 (12/25 : 100 → 60, 원점이 60 에서 안 떨려서). 떨리면 50 · 서는 게 느리거나 드라이브 알람 0xB00 이면 80 */
#define AM_HOME_TIMEOUT_MS  60000   /* H05_35 */
/* H05_58 원점 벽 닿음 토크 (0.1%, X 만) : 순서 = 움직일 때 토크 < 닿음 토크 < 힘 제한 (X_TORQUE_MAX). 힘 제한보다 크면 영원히 못 닿음 (12/14) */
#define X_HOME_TORQUE       350     /* [현장] X (3 · 6) : 벽 닿음 기준이면서 원점 동안 X 가 낼 수 있는 최대 힘 (0.1%). 너무 낮으면 힘이 모자라 가다 서다 · 흔들림 → 가짜 원점 (12/14 · 12/25 : 300 이 그랬음 → 450). 부딪힘 알람 X_TORQUE_HIT (900) 보다는 아래 */
#define Y_HOME_MODE         0      /* [현장] Y (1 · 4) 원점 방식 H05_31 (12/14) : 0 = 원점 센서 (DI2, 12/25) 를 아래 쪽으로 찾기 · 10 = 아래 벽 토크 (닿음 토크는 드라이브 값, 공장 100%. Y 토크 숫자는 12/25 없앰). 숫자만 바꿈. 12/14 : 0 은 원점 복귀 안 됨 → 10 */
/* H02_02 (회전 방향) 은 6대 다 손대지 않음 → 방향은 a_motor.c x_move · y_move · AM_Read · AM_Jog 의 "바로 달린 모터" 줄이 맞춤 (12/25 부터 X · Y 네 대 다 그대로) */

/* 기본 기능 (id = 드라이브 주소 : 1 A-Y · 2 A-틸트 · 3 A-X · 4 B-Y · 5 B-틸트 · 6 B-X, 듀얼 11/23) */
int AM_Init(uint8_t id);                            /* id 설정 + 서보 켜기 */
int x_move(uint8_t id, int32_t pulse, int percent); /* X (3 · 6) 원점 0 기준 자리로 (펄스, mm 는 X_MM). 절대 (12/25) */
int y_move(uint8_t id, int32_t pulse, int percent); /* Y (1 · 4) · 틸트 (2 · 5) 원점 0 기준 자리로 (펄스, mm 는 Y_MM). 절대 */
int x_home(uint8_t id);                             /* X 토크 원점 출발 (안 기다림) */
int y_home(uint8_t id);                             /* Y 토크 원점 출발 (안 기다림) */
int home_end(uint8_t id);                           /* 원점 끝났나 (X · Y 같이, 한 번 물음) : 닿음 + 5cm 도착 → 0 잡고 1 / 아직 0 */
int AM_Stop(uint8_t id);                            /* 멈춤 : 이동 · 원점 · JOG 따로 다 보냄 */
int AM_Jog(uint8_t id, int dir, int percent);      /* 수동 JOG : +1 코드 + 쪽 (Y 위 · x2 쪽) / -1 반대 / 0 멈춤 (DI8 · DI9) */
int AM_EStop(int on);                               /* 비상정지 DI5 : 6대 다 */
/* 상태 읽기 */
/* 위치 · 상태 = 칠판 A_Y … B_X (아래, Bus_Task 가 MOTOR_MS 마다 적음). AM_Arrive 는 칠판만 봄 */
int AM_ReadReg(uint8_t id, uint16_t reg, int32_t *out, uint8_t qty, uint8_t tries, uint32_t rx_ms);
                                            /* id 레지스터 읽기 : qty 1 = 16bit · 2 = 32bit, tries 번 묻고 rx_ms 기다림 (보통 MOTOR_RETRY · Y_RX_MS) */
int AM_Arrive(uint8_t id, int32_t pulse);   /* pulse 자리에 도착할 때까지 기다림 (±100펄스 창. MOVE_MS 30초 넘으면 실패 0) */
int AM_Read(uint8_t id);                    /* (Bus_Task) 위치 H0B_07 + 고장 코드 H0B_34 → 칠판 (한 번씩, MOTOR_WAIT_MS). 받으면 1 */

/* 칠판 : 모터 한 대 = 한 묶음 (위치 펄스 · 고장 코드 · 놓친 횟수 · 토크 · FRAM 높이 · 위치 진짜) (12/02 : 옛 am[] · y_home_setting[] · Remember_pos[]) */
extern volatile MOTOR A_Y, A_TILT, A_X;     /* 1채널 : 모터 1 · 2 · 3 */
extern volatile MOTOR B_Y, B_TILT, B_X;     /* 2채널 : 모터 4 · 5 · 6 */

/* 보조 기능 */
int AM_AlarmReset(void);                    /* 드라이브 알람 리셋 : 6대 다 */

/* 보드레이트 변경 : 드라이브 통신 속도 처음 바꿀 때 한 번 쓰는 도구 */
int AM_BaudInit(void);                    /* AIM 4대 57600 → 115200 (Bus_Task 가 켤 때, 이미 115200 이면 바로 끝, 12/03) */

#endif /* INC_A_MOTOR_H_ */
