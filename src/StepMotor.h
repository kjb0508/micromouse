// StepMotor.h

#ifndef _STEPMOTOR_H_
#define _STEPMOTOR_H_

#include <stdint.h>

#ifndef TRUE
#define TRUE 1 // 논리값 참 정의
#endif
#ifndef FALSE
#define FALSE 0 // 논리값 거짓 정의
#endif

#define BLOCK_MM 180 // 미로 1블럭 길이 정의 (mm)
#define MOTOR_STEP 400 // 바퀴 1회전 스텝 수 정의 (1-2상 여자)
#define WHEEL_DIA_MM10 520 // 바퀴 지름 52mm 정의 (0.1mm 단위)
#define WHEEL_TRK_MM10 870 // 바퀴 중심 간 거리 87mm 정의 (0.1mm 단위)

#define DIR_CW (+1) // 상 인덱스 증가 방향 정의
#define DIR_CCW (-1) // 상 인덱스 감소 방향 정의
#define DIR_FWD DIR_CW // 전진 방향 정의
#define DIR_BWD (-(DIR_FWD)) // 후진 방향 정의

#define PERIOD_START_US 5000 // 직진 출발, 정지 스텝 주기 정의 (5ms)
#define PERIOD_MIN_US 2500 // 직진 정속 스텝 주기 정의 (2.5ms)
#define ACCEL_STEPS 220 // 직진 가감속 스텝 수 정의 (반블럭 90mm)
#define TURN_ACCEL_STEPS 150 // 회전 가감속 스텝 수 정의
#define PERIOD_LIMIT_US 1700 // 최소 스텝 주기 제한 정의 (32비트 연산 범위 보호)

#define TURN_START_US 10000 // 회전 출발, 정지 스텝 주기 정의 (10ms)
#define TURN_MIN_US 5000 // 회전 정속 스텝 주기 정의 (5ms)

#define TURN_CAL_NUM 180 // 회전 보정 계수 분자 정의
#define TURN_CAL_DEN 172 // 회전 보정 계수 분모 정의
#define TURN_CCW_TRIM 1 // CCW 회전 추가 감소 스텝 수 정의

#define RUN_INFINITE 0xFFFF // 연속 직진 시 남은 스텝 표시값 정의

void InitializeStepMotor(void); // 모터 포트, 타이머, 가속 테이블 초기화 함수
void MotorMove(int8_t dirL, int8_t dirR, uint16_t steps); // 방향, 스텝 수 지정 직진 속도 구간 시작 함수
void MotorPause(void); // 남은 스텝 보존 즉시 정지 함수
void MotorResume(void); // 남은 스텝 재주행 함수
uint8_t MotorIsBusy(void); // 주행 중 여부 반환 함수
void MotorRelease(void); // 정지 중 코일 전류 차단 함수 (다음 동작 시작 시 자동 재인가)
uint16_t StepsForDistance(uint16_t mm); // 직진 거리 스텝 수 변환 함수
uint16_t StepsForTurn(uint16_t deg); // 회전 각도 스텝 수 변환 함수
void MotorSetMaxSpeed(uint16_t periodMinUs); // 직진 최고 속도 변경 함수
void MotorForward(uint16_t mm); // mm 직진 함수
void MotorBackward(uint16_t mm); // mm 후진 함수
void MotorTurnCW(uint16_t deg); // 제자리 CW 회전 함수
void MotorTurnCCW(uint16_t deg); // 제자리 CCW 회전 함수
void MotorTurnCCWSteps(uint16_t steps); // 스텝 수 지정 제자리 CCW 회전 함수
void MotorTurnCWSteps(uint16_t steps); // 스텝 수 지정 제자리 CW 회전 함수
uint16_t MotorGetSteps(void); // 출발점 기준 좌우 평균 구동 스텝 수 반환 함수
int16_t MotorGetDiff(void); // 출발점 기준 좌우 구동 스텝 수 차이 반환 함수 (왼쪽 - 오른쪽, 양수면 시계 방향으로 틀어짐)
void MotorStopAt(uint16_t steps); // 연속 직진 중 출발점 기준 지정 스텝 위치 정지 함수
void MotorRunForward(void); // 가속 후 연속 직진 시작 함수
void MotorStopSmooth(void); // 연속 직진 감속 정지 함수
void MotorStopIn(uint16_t steps); // 직진 중 지정 스텝 이내 감속 정지 함수
void MotorSetAdjust(int16_t adjL, int16_t adjR); // 좌우 속도 보정량 설정 함수 (TCNT 계수, 양수 가속)

#endif
