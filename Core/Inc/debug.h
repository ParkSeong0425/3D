/*
 * debug.h : 로그 50001 — 문장 모음 (로그 문장을 고칠 땐 여기만) + 로그 칸 함수 (debug.c)
 */
#ifndef INC_DEBUG_H_
#define INC_DEBUG_H_

#define LOG_SIZE    512     /* 로그 칸 크기 : 노트북이 없는 동안 이만큼 모아 둠 (넘으면 새 줄 버림) */

/* 로그 한 줄 쌓기 (아무 태스크) : printf 처럼 문장 + 값. 보내기는 net.c log_port (Comm_Task)
   format 표시 : %d · %c 개수와 값 개수가 다르면 빌드 때 경고로 알려 줌 */
void Log_Debug(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int  Log_Take(char *out);       /* (net.c) 쌓인 로그를 out(LOG_SIZE 칸)에 꺼내고 비움 → 글자 수 */

/* ── 원점 (run.c motor_basic_init) ── */
#define LOG_HOME_START          "HOME  start"
#define LOG_HOME_DONE           "HOME  done"
#define LOG_HOME_FAIL           "HOME  FAIL"
#define LOG_HOME_NO_ANSWER      "HOME  ID %d no answer -> check DIP / RS485 / power"    /* 주소 (AIM 6대, 듀얼) */

/* ── 이동 시작 (cmd.c CMD_Run MI · MO · PO) : 명령 2글자, 렉, 열, 단 ── */
#define LOG_MOVE                "%c%c  rack %d  Block %d  floor %d  Move"
#define LOG_MOVE_DONE           "%c%c  rack %d  Block %d  floor %d  %s  %lu ms"                   /* Complete / FAIL, 걸린 시간 (run.c Motor_Run) */

/* ── 로더마다 (run.c, 12/09) : 로더 글자 A · B ── */
#define LOG_TILT_START          "PO  loader %c  tilt start  rack %d  floor %d"                   /* PO 쏟기 시작 ('T') */
#define LOG_TILT_DONE           "PO  loader %c  tilt done  %lu ms"                               /* PO 쏟기 끝 ('O'), 걸린 시간 */
#define LOG_WAIT                "MOVE  loader %c  wait : %c %s  X %d  Y %d"                       /* 길 막힘 시작 : 상대 글자 · tilting / moving / standing · 상대 자리 mm */
#define LOG_WAIT_GO             "MOVE  loader %c  go  after %lu ms"                               /* 기다림 끝 → 출발, 기다린 시간 */
#define LOG_RETRIG              "MOVE  ID %d  not started 1 s -> start again  pos %ld"            /* AM_Arrive : 1초 안 움직임 → 출발 신호 다시 (주소, 칠판 펄스, 12/14) */
#define LOG_X_JUMP              "MOVE  ID %d  X count jumped 1 turn : %ld -> %ld fixed"             /* AM_Read : X 숫자가 진짜 간 거리와 한 바퀴 (69mm) 다름 → 바로잡음 (주소, 앞 바퀴 · 지금 드라이브 숫자, 12/25) */
#define LOG_NAK                 "NAK %.2s  A %c%c q%lu  B %c%c q%lu  state %c"                  /* MI · MO · PO 못 받음 (cmd.c) : 그때 두 로더 글자 · 큐 개수 · 기계 상태 */
#define LOG_DONE_FULL          "DONE  full (PC no ANS) -> %s lost"                               /* 완료응답 줄 4칸 다 참 → 버림 (cmd.c Done_Send) */

/* ── 알람 (alarm.c) ── */
#define LOG_A01             "ALARM 01 REASON SOMETHING IS WRONG BY COMMUNICATION"
#define LOG_A03_REASON       "ALARM 02 ~ 04 REASON IS DRIVE ERROR CHECK THIS BY AIMMOTOR DATASHEET"
#define LOG_A03_REASON_REG   "ALARM %02d  ID %d  H0B_34 = 0x%04X  %s"  /* 번호, 주소, 값, 이름 (AIM 6대, 듀얼) */
#define LOG_FY_UNKNOWN      "HOME  FRAM X or Y unknown -> robots must be apart in X"   /* 켤 때 FRAM 높이 모름 (11/27) */
#define LOG_FP_EMPTY       "HOME  stop : no PC setting -> send FS, FP_1_2_800_20, FP_1_=_550_340"   /* 입고 Y · 방어벽 0 (11/27) */
#define LOG_A02_HIT         "ALARM 02  X HIT : torque x1 %d  x2 %d (0.1%%) -> check what X hit"   /* X 부딪힘 (11/26) : 두 X 토크 */
#define LOG_A05              "ALARM 05 REASON IS X CAN NOT MOVE OR SO LATE"
#define LOG_A06              "ALARM 06 REASON IS Y CAN NOT MOVE OR SO LATE"
#define LOG_A07              "ALARM 07 REASON IS T CAN NOT MOVE OR SO LATE"
#define LOG_A_MISS           "ALARM %02d  ID %d no answer -> check DIP / RS485 / power"      /* 번호, 주소 (AIM 6대 중 한 대, 듀얼) */
#define LOG_A09              "ALARM 09  Manager USE Emergency stop NOW"
#define LOG_A10_REASON       "ALARM 10 REASON IS SO FAST TOUCHED BY SOMETHING"
#define LOG_A10              "ALARM 10  HOME FAIL (timeout / no answer) -> RESET then RUN"
#define LOG_A11              "ALARM 11  all motors no answer -> check UART2 RS485 cable / motor power"   /* 6대 다 대답 없음 */
#define LOG_A12              "ALARM 12  LAN cable unplugged while working"           /* 일하는 중 보드 랜선 빠짐 */
#define LOG_ALARM_CLEAR      "ALARM RESET CLEAR, RODER WILL BE GO HOME"
#define LOG_I_REBOOT         "I / HOME : stop 6 motors + reboot (drive alarm reset + home after power on)"   /* cmd.c CMD_I (12/04 : 늘) */

/* ── 이벤트 (일시정지 · 만재 · 카드 · PC 명령) ── */
#define LOG_PAUSE_SET        "PAUSE %c  rack %d  (M stop / F manjae / S card / T tilt, rack 0 = all)"   /* status.c Pause_Set */
#define LOG_MANJAE_FULL     "MANJAE SENSOR FULL OVER 2s"                /* manjae.c Manjae_Timer_2s (알림만, PO 는 run.c PO 정지선이 멈춤) */
#define LOG_MANJAE_CHANGE   "MANJAE  rack1 %d%d%d%d  rack2 %d%d%d%d  rack3 %d%d%d%d  rack4 %d%d%d%d"    /* manjae.c : 바뀔 때마다 렉별 1 ~ 4단 (1 = 만재, 12/23) */
#define LOG_MANJAE_NONE     "MANJAE  board %d no answer -> check CAN3 cable / switch / power"         /* manjae.c : 만재 보드 1 · 2 대답 없음 (마지막 값 그대로 둠) */
#define LOG_LAMP_NONE       "LAMP  board 101 no answer -> check CAN3 cable / switch / power"          /* lamp.c Lamp_Send : 램프 보드가 받았다고 안 함 */
#define LOG_CAN3_RESTART    "CAN3 RESTART  bus off %d  tec %d  last error %d"                         /* fdcan.c CAN3_Check : 끊김 · 막힘 → 껐다 켬 */
#define LOG_CARD_OUT       "SEEDING WALL CARD OUT"                     /* rfid.c Rfid_Check (2초 넘게 없음 알림만, PO 는 run.c PO 정지선이 멈춤) */
#define LOG_RFID_PC          "READER WAS CHECKED BY PC COMMAND \"R\""     /* 문자열 안 큰따옴표는 \" */
#define LOG_CHECK_PC         "RODER WAS CHECKED BY PC COMMAND \"C\""
#define LOG_PAUSE_PC         "RODER WAS STOPPED BY PC COMMAND \"S\""
#define LOG_CLEAR            "EVENT PROBLEM CLEAR, RODER WILL BE DO WORK"


#endif /* INC_DEBUG_H_ */
