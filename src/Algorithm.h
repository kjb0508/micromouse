// Algorithm.h

#ifndef _ALGORITHM_H_
#define _ALGORITHM_H_

#ifndef TRUE
#define TRUE 1 // 논리값 참 정의
#endif
#ifndef FALSE
#define FALSE 0 // 논리값 거짓 정의
#endif

#define MODE_NUM 6 // 전체 모드 개수 정의
#define MODE_MOTOR 0 // Mode 1 Motor Test 정의 (LED1)
#define MODE_SENSOR 1 // Mode 2 Sensor Test 정의 (LED2)
#define MODE_CAL 2 // Mode 3 Calibration 정의 (LED3)
#define MODE_MAP 3 // Mode 4 좌수법 지도 저장 주행 정의 (LED4)
#define MODE_SEND 4 // Mode 5 저장 지도 전송 정의 (LED1, LED4)
#define MODE_SHORT 5 // Mode 6 최단거리 주행 정의 (LED2, LED4)

#define TEST_BLOCK 3 // Mode 1 등속 구간 블럭 수 정의
#define START_DELAY_MS 500 // 버튼 입력 후 출발 대기 시간 정의
#define SENSOR_PERIOD_MS 200 // Mode 2 센서값 전송 주기 정의
#define CAL_HOLD_MS 500 // Mode 3 완료 표시 유지 시간 정의
#define FILTER_T 3 // 센서 평균 필터 샘플 수 정의 (2^3 = 8회)

// 보정 감도 단계별 설정 안내 (아래 ADJ_KP_SHIFT, ADJ_KD, ADJ_LIMIT 세 값만 바꿔서 단계 선택)
// 0단계 (기본): ADJ_KP_SHIFT 2, ADJ_KD 1, ADJ_LIMIT 45 > 시뮬 8x8 미로 600판 중 589판 도착, 충돌 11회
// 1단계 (추천 시작): ADJ_KP_SHIFT 1, ADJ_KD 2, ADJ_LIMIT 45 > 비례 보정 2배, 592판 도착, 충돌 5회 (보정량 상한 그대로라 탈조 위험 없음)
// 2단계: ADJ_KP_SHIFT 0, ADJ_KD 2, ADJ_LIMIT 45 > 비례 보정 4배, 600판 도착, 충돌 2회 (직진이 좌우로 흔들리면 1단계로 복귀)
// 3단계: ADJ_KP_SHIFT 0, ADJ_KD 2, ADJ_LIMIT 60 > 보정량 상한 증가, 599판 도착, 충돌 2회 (속도 최대 약 10% 변경, 탈조 생기면 2단계로 복귀)
// 주의: ADJ_LIMIT만 올리는 것은 효과 없음 (ADJ_KP_SHIFT 2에서 LIMIT 60 > 587판, 70 > 585판), 시뮬은 센서 튐과 탈조를 반영하지 않으므로 실제 주행으로 확인
#define ADJ_PERIOD_MS 10 // 자세 보정 주기 정의
#define ADJ_KP_SHIFT 1 // 비례 보정 계수 정의 (센서 편차 / 2 = TCNT 보정량, 2면 / 4, 1이면 / 2, 0이면 / 1, 작을수록 보정 강함)
#define ADJ_KD 2 // 미분 보정 계수 정의 (10ms당 편차 변화량 x 2 = TCNT 보정량, 2면 벽 쪽으로 틀어지는 속도 더 강하게 억제)
#define ADJ_DEADBAND 10 // 중앙 허용 편차 정의 (센서값)
#define ADJ_LIMIT 45 // 최대 보정량 정의 (정속 주기 625계수의 약 7%, 60이면 약 10%)
#define WALL_SHIFT 1 // 자세 보정 벽 유무 판단 기준 정의 (보정 기준값의 1/2, 벽 끝 구간 보정 제외)
#define HOLD_K 2 // 방향 유지 보정 계수 정의 (좌우 스텝 차이 1당 TCNT 보정량)
#ifndef FRONT_ADJ_OFF_SHIFT
#define FRONT_ADJ_OFF_SHIFT 0 // 옆벽 보정 중단 정면 벽 기준 정의 (0 전방 기준값 이상 = 정지 위치 도달 시에만 중단, 1 기준값의 1/2 이상 = 정지 직전 반 블럭 이내 중단)
#endif

#define ADJ_NONE 0 // 보정 없음 정의 (양쪽 벽 없음)
#define ADJ_BOTH 1 // 양쪽 벽 중앙 추종 정의
#define ADJ_LEFT 2 // 좌측 벽만 추종 정의
#define ADJ_RIGHT 3 // 우측 벽만 추종 정의

#define JUDGE_SHIFT 1 // 블럭 중앙 벽 유무 판단 기준 정의 (기준값의 1/2)
#define TURN_DEG 90 // 좌회전, 우회전 각도 정의
#define TURN_180_STEPS 350 // 제자리 180도 회전 스텝 수 정의 (90도 175스텝 x 2, 덜 돌면 4씩 증가)
#define TURN_CW_EXTRA 0 // 우회전 추가 스텝 수 정의 (1스텝 약 0.5도, 실측값)
#define TURN_CCW_EXTRA 0 // 좌회전 추가 스텝 수 정의 (1스텝 약 0.5도, 실측값)
#define TURN_WAIT_MS 500 // 회전 후 대기 시간 정의
#define STOP_WAIT_MS 100 // 블럭 중앙 정지 후 벽 판단 전 대기 시간 정의
#define LOOK_MM 90 // 블럭 중앙 출발 후 첫 측면 벽 판단 위치 정의 (블럭 경계, 이후 1블럭마다 판단)
#define SIDE_OPEN_CNT 2 // 측면 통로 연속 감지 횟수 정의 (노이즈 방지)
#define FRONT_DETECT_SHIFT 2 // 주행 중 정면 벽 감지 기준 정의 (전방 기준값의 1/4)
#define FRONT_STOP_CNT 2 // 정면 벽 연속 감지 횟수 정의 (노이즈 방지)
#define PASS_MAX 16 // 한 번 연속 직진 시 저장 가능한 최대 블럭 수 정의
#define PASS_NONE 0xFF // 지나간 블럭 벽 미측정 표시값 정의
#define FRONT_SLOW_SHIFT 2 // 정면 벽 정지 시작 기준 정의 (전방 기준값 - 전방 기준값의 1/4 = 3/4 지점)
#define FRONT_STOP_STEPS 30 // 정면 벽 정지 시작 후 정지까지 스텝 수 정의 (약 12mm)

#define MAZE_X 15 // 지도 가로 칸 수 정의 (8x8 미로 전용, 출발점 좌우로 7칸씩)
#define MAZE_Y 15 // 지도 세로 칸 수 정의 (8x8 미로 전용, 출발점 앞뒤로 7칸씩, 어느 칸 어느 방향 출발도 저장)
#define START_X 7 // 출발 블럭 x 좌표 정의 (지도 가로 중앙)
#define START_Y 7 // 출발 블럭 y 좌표 정의 (지도 세로 중앙)

#define HEAD_N 0 // 북쪽 방향 정의 (출발 방향)
#define HEAD_E 1 // 동쪽 방향 정의
#define HEAD_S 2 // 남쪽 방향 정의
#define HEAD_W 3 // 서쪽 방향 정의

#define WALL_N 0x01 // 북쪽 벽 비트 정의
#define WALL_E 0x02 // 동쪽 벽 비트 정의
#define WALL_S 0x04 // 남쪽 벽 비트 정의
#define WALL_W 0x08 // 서쪽 벽 비트 정의
#define LOCAL_MASK 0x0B // 로봇 기준 전방, 우측, 좌측 벽 비트 정의 (후방 제외)
#define PATH_SET 0x10 // 진행 방향 저장 표시 비트 정의
#define PATH_SHIFT 5 // 진행 방향 저장 비트 위치 정의 (2비트, 0 북 1 동 2 남 3 서)
#define VISIT 0x80 // 벽 측정 블럭 표시 비트 정의
#define KNOWN_SHIFT 8 // 측정 완료 방향 비트 위치 정의 (4비트, 벽 비트와 같은 순서)

#define EE_MAGIC 0xA7 // EEPROM 저장값 유효 표시값 정의 (지도 크기 15x15 변경으로 이전 저장 지도 무시)
#define EE_MAP_ADDR 16 // 지도 EEPROM 저장 시작 주소 정의 (표시값 1, 위치 3, 저장 범위 4, 지도)
#define EE_CAL_MAGIC 0xC3 // 보정값 EEPROM 저장 유효 표시값 정의
#define EE_CAL_ADDR 4000 // 보정값 EEPROM 저장 시작 주소 정의 (표시값 1, 보정값 10, 지도 저장 영역과 겹치지 않게 끝쪽)
#define SAVE_HOLD_MS 500 // 지도 저장 완료 표시 유지 시간 정의

#define DIST_NONE 0xFF // 거리 미계산 표시값 정의 (최단 경로 최대 254블럭)
#define QUEUE_N 128 // 거리 계산 대기열 크기 정의 (2의 거듭제곱)

#endif
