// StepMotor.c

#include <avr/io.h>
#include <avr/interrupt.h>
#include "StepMotor.h"

#define PHASE_N 8 // 1-2상 여자 한 주기 스텝 수 정의
#define TICK_US 4 // 타이머 1계수 시간 정의 (Prescaler 64)
#define TIMER_ON 0x03 // Prescaler 64 클럭 선택값 정의

static const uint8_t rotateR[PHASE_N] = {0b1001, 0b0001, 0b0101, 0b0100, 0b0110, 0b0010, 0b1010, 0b1000}; // 오른쪽 모터 상 순서 정의
static const uint8_t rotateL[PHASE_N] = {0b1001, 0b1000, 0b1010, 0b0010, 0b0110, 0b0100, 0b0101, 0b0001}; // 왼쪽 모터 상 순서 정의 (역순)

static uint16_t gRampRun[ACCEL_STEPS]; // 직진 가속 테이블
static uint16_t gRampTurn[TURN_ACCEL_STEPS]; // 회전 가속 테이블
static const uint16_t *volatile gRamp = gRampRun; // 현재 사용 가속 테이블
static volatile uint16_t gRampLen = ACCEL_STEPS; // 현재 가속 테이블 길이

static volatile int8_t gIdxL = 0, gIdxR = 0; // 좌우 상 인덱스
static volatile int8_t gDirL = DIR_FWD, gDirR = DIR_FWD; // 좌우 회전 방향
static volatile uint16_t gRemainL = 0, gRemainR = 0; // 좌우 남은 스텝 수
static volatile uint16_t gDoneL = 0, gDoneR = 0; // 좌우 구동 스텝 수
static volatile uint8_t gRunMode = FALSE; // 연속 직진 여부
static volatile uint8_t gAdjOn = FALSE; // 직진 보정 허용 여부 (연속 직진 시작부터 정지까지, 감속 구간 포함)
static volatile uint16_t gTarget = 0; // 보정 직진 목표 스텝 수 (0 목표 없음)
static volatile int16_t gAdjL = 0, gAdjR = 0; // 좌우 속도 보정량 (TCNT 계수)

static uint32_t isqrt32(uint32_t x) // 정수 제곱근 반환 함수
{
    uint32_t res = 0, bit = 1UL << 30; // 결과값, 시작 비트 초기화
    while (bit > x) bit >>= 2; // 시작 비트 축소
    while (bit != 0) // 자리별 제곱근 계산 반복
    {
        if (x >= res + bit) { x -= res + bit; res = (res >> 1) + bit; } // 해당 자리 1 확정
        else res >>= 1; // 해당 자리 0 확정
        bit >>= 2; // 다음 자리 이동
    }
    return res; // 제곱근 반환
}

static void BuildRampTable(uint16_t *tbl, uint16_t len, uint16_t periodStartUs, uint16_t periodMinUs) // 가속 테이블 생성 함수
{
    uint32_t v0 = (8UL * 1000000UL) / periodStartUs; // 시작 속도 계산
    uint32_t v1 = (8UL * 1000000UL) / periodMinUs; // 최고 속도 계산
    uint16_t r; // 테이블 번호 변수
    for (r = 0; r < len; r++) // 테이블 전체 생성 반복
    {
        uint32_t v2 = v0 * v0 + (v1 * v1 - v0 * v0) * r / (len - 1); // r번째 속도 제곱 계산
        uint32_t v = isqrt32(v2); // r번째 속도 계산
        uint32_t ticks = (8UL * 1000000UL / TICK_US) / v; // 스텝 주기 계수값 환산
        tbl[r] = (uint16_t)(65536UL - ticks); // TCNT 초기값 저장
    }
}

static inline uint16_t RampReload(uint16_t done, uint16_t remain) // 구간 위치별 TCNT 초기값 반환 함수
{
    uint16_t r = (done < remain - 1) ? done : (remain - 1); // 출발점, 도착점 중 가까운 쪽 선택
    if (r >= gRampLen) r = gRampLen - 1; // 정속 구간 최고 속도 유지
    return gRamp[r]; // TCNT 초기값 반환
}

void InitializeStepMotor(void) // 모터 포트, 타이머, 가속 테이블 초기화 함수
{
    PORTD &= 0x0F; // PORTD 상위 4비트 초기화
    DDRD |= 0xF0; // 왼쪽 모터 PORTD 상위 4비트 출력 설정
    PORTE &= 0x0F; // PORTE 상위 4비트 초기화
    DDRE |= 0xF0; // 오른쪽 모터 PORTE 상위 4비트 출력 설정

    PORTD = (PORTD & 0x0F) | (rotateL[gIdxL] << 4); // 왼쪽 회전자 초기 상 정렬
    PORTE = (PORTE & 0x0F) | (rotateR[gIdxR] << 4); // 오른쪽 회전자 초기 상 정렬

    BuildRampTable(gRampRun, ACCEL_STEPS, PERIOD_START_US, PERIOD_MIN_US); // 직진 가속 테이블 생성
    BuildRampTable(gRampTurn, TURN_ACCEL_STEPS, TURN_START_US, TURN_MIN_US); // 회전 가속 테이블 생성

    TCCR1A = 0x00; // Timer1 Normal Mode 설정
    TCCR1B = 0x00; // Timer1 정지 상태 설정
    TCCR3A = 0x00; // Timer3 Normal Mode 설정
    TCCR3B = 0x00; // Timer3 정지 상태 설정

    TIMSK |= (1 << TOIE1); // Timer1 오버플로우 인터럽트 허용
    ETIMSK |= (1 << TOIE3); // Timer3 오버플로우 인터럽트 허용

    gRemainL = gRemainR = 0; // 정지 상태 초기화
}

static void StartTimers(void) // 좌우 타이머 동시 시작 함수
{
    PORTD = (PORTD & 0x0F) | (rotateL[gIdxL] << 4); // 왼쪽 코일 전류 다시 인가 (현재 상 유지)
    PORTE = (PORTE & 0x0F) | (rotateR[gIdxR] << 4); // 오른쪽 코일 전류 다시 인가 (현재 상 유지)
    TCNT1 = gRamp[0]; // 왼쪽 첫 스텝 최저 속도 설정
    TCNT3 = gRamp[0]; // 오른쪽 첫 스텝 최저 속도 설정
    TCCR1B = TIMER_ON; // Timer1 시작
    TCCR3B = TIMER_ON; // Timer3 시작
}

static void StartMove(const uint16_t *tbl, uint16_t len, int8_t dirL, int8_t dirR, uint16_t steps) // 가속 테이블 지정 구간 시작 함수
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 설정 중 인터럽트 차단
    gRamp = tbl; // 가속 테이블 선택
    gRampLen = len; // 테이블 길이 저장
    gDirL = dirL; gDirR = dirR; // 좌우 방향 저장
    gRemainL = gRemainR = steps; // 목표 스텝 수 저장
    gDoneL = gDoneR = 0; // 구동 스텝 수 초기화
    gRunMode = FALSE; // 구간 주행 설정
    gTarget = 0; // 보정 직진 목표 해제
    gAdjL = gAdjR = 0; // 속도 보정량 초기화
    gAdjOn = FALSE; // 직진 보정 해제 (회전, 구간 주행)
    if (steps != 0) StartTimers(); // 타이머 시작
    SREG = sreg; // 인터럽트 상태 복구
}

void MotorMove(int8_t dirL, int8_t dirR, uint16_t steps) // 직진 속도 구간 시작 함수
{
    StartMove(gRampRun, ACCEL_STEPS, dirL, dirR, steps); // 직진 가속 테이블 적용
}

void MotorPause(void) // 남은 스텝 보존 즉시 정지 함수
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 인터럽트 차단
    TCCR1B = 0x00; // Timer1 정지
    TCCR3B = 0x00; // Timer3 정지
    SREG = sreg; // 인터럽트 상태 복구
}

void MotorResume(void) // 남은 스텝 재주행 함수
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 인터럽트 차단
    if (gRemainL != 0 || gRemainR != 0) // 남은 스텝 존재 확인
    {
        gDoneL = gDoneR = 0; // 가속부터 재시작 설정
        StartTimers(); // 타이머 재시작
    }
    SREG = sreg; // 인터럽트 상태 복구
}

void MotorRelease(void) // 정지 중 코일 전류 차단 함수 (대기 중 모터, 드라이버 발열 감소, 다음 동작 시작 시 자동 재인가)
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 설정 중 인터럽트 차단
    if (TCCR1B == 0x00 && TCCR3B == 0x00) // 좌우 타이머 모두 정지 상태일 때만
    {
        PORTD &= 0x0F; // 왼쪽 모터 상 출력 차단
        PORTE &= 0x0F; // 오른쪽 모터 상 출력 차단
    }
    SREG = sreg; // 인터럽트 상태 복구
}

uint8_t MotorIsBusy(void) // 주행 중 여부 반환 함수
{
    uint8_t busy; // 주행 중 여부 변수
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 읽는 중 인터럽트 차단
    busy = (gRemainL != 0) || (gRemainR != 0); // 남은 스텝 존재 여부 저장
    SREG = sreg; // 인터럽트 상태 복구
    return busy; // 주행 중 여부 반환
}

void MotorSetMaxSpeed(uint16_t periodMinUs) // 직진 최고 속도 변경 함수
{
    if (periodMinUs < PERIOD_LIMIT_US) periodMinUs = PERIOD_LIMIT_US; // 최소 주기 제한
    if (periodMinUs > PERIOD_START_US) periodMinUs = PERIOD_START_US; // 최대 주기 제한
    BuildRampTable(gRampRun, ACCEL_STEPS, PERIOD_START_US, periodMinUs); // 직진 가속 테이블 재생성
}

uint16_t StepsForDistance(uint16_t mm) // 직진 거리 스텝 수 변환 함수
{
    uint32_t circ_um = (uint32_t)WHEEL_DIA_MM10 * 100UL * 355UL / 113UL; // 바퀴 둘레 계산 (um)
    uint32_t num = (uint32_t)mm * 1000UL * MOTOR_STEP; // 거리 x 1회전 스텝 수 계산
    return (uint16_t)((num + circ_um / 2) / circ_um); // 스텝 수 반환 (반올림)
}

uint16_t StepsForTurn(uint16_t deg) // 회전 각도 스텝 수 변환 함수
{
    uint32_t num = (uint32_t)MOTOR_STEP * WHEEL_TRK_MM10 * deg; // 회전 호 길이 분자 계산
    uint32_t den = (uint32_t)WHEEL_DIA_MM10 * 360UL; // 바퀴 둘레 분모 계산
    uint32_t steps = (num + den / 2) / den; // 이론 스텝 수 계산
    return (uint16_t)((steps * TURN_CAL_NUM + TURN_CAL_DEN / 2) / TURN_CAL_DEN); // 실측 보정 스텝 수 반환
}

void MotorForward(uint16_t mm) { MotorMove(DIR_FWD, DIR_FWD, StepsForDistance(mm)); } // 좌우 전진
void MotorBackward(uint16_t mm) { MotorMove(DIR_BWD, DIR_BWD, StepsForDistance(mm)); } // 좌우 후진
void MotorTurnCW(uint16_t deg) { StartMove(gRampTurn, TURN_ACCEL_STEPS, DIR_FWD, DIR_BWD, StepsForTurn(deg)); } // 왼쪽 전진, 오른쪽 후진
void MotorTurnCCW(uint16_t deg) { StartMove(gRampTurn, TURN_ACCEL_STEPS, DIR_BWD, DIR_FWD, StepsForTurn(deg) - TURN_CCW_TRIM); } // 왼쪽 후진, 오른쪽 전진
void MotorTurnCCWSteps(uint16_t steps) { StartMove(gRampTurn, TURN_ACCEL_STEPS, DIR_BWD, DIR_FWD, steps); } // 지정 스텝 CCW 회전
void MotorTurnCWSteps(uint16_t steps) { StartMove(gRampTurn, TURN_ACCEL_STEPS, DIR_FWD, DIR_BWD, steps); } // 지정 스텝 CW 회전

uint16_t MotorGetSteps(void) // 출발점 기준 좌우 평균 구동 스텝 수 반환 함수
{
    uint16_t avg; // 좌우 평균 스텝 수 변수
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 읽는 중 인터럽트 차단
    avg = (uint16_t)(((uint32_t)gDoneL + gDoneR) >> 1); // 좌우 평균 구동 스텝 수 계산
    SREG = sreg; // 인터럽트 상태 복구
    return avg; // 평균 스텝 수 반환
}

int16_t MotorGetDiff(void) // 출발점 기준 좌우 구동 스텝 수 차이 반환 함수 (왼쪽 - 오른쪽)
{
    int16_t diff; // 좌우 스텝 수 차이 변수
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 읽는 중 인터럽트 차단
    diff = (int16_t)(gDoneL - gDoneR); // 왼쪽 - 오른쪽 구동 스텝 수
    SREG = sreg; // 인터럽트 상태 복구
    return diff; // 스텝 수 차이 반환
}

void MotorStopAt(uint16_t steps) // 연속 직진 중 출발점 기준 지정 스텝 위치 정지 함수
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 설정 중 인터럽트 차단
    if (gRunMode) gTarget = steps; // 정지 목표 스텝 수 저장 (감속 시작은 ISR에서 판단)
    SREG = sreg; // 인터럽트 상태 복구
}

static void CheckTarget(void) // 보정 직진 목표 도달 전 감속 시작 확인 함수
{
    uint16_t avg, r; // 평균 스텝 수, 속도 단계 변수
    if (gTarget == 0) return; // 목표 없음
    avg = (uint16_t)(((uint32_t)gDoneL + gDoneR) >> 1); // 좌우 평균 구동 스텝 수 계산
    r = (avg < gRampLen) ? avg : (gRampLen - 1); // 현재 속도 단계 계산
    if (avg + r + 1 >= gTarget) // 감속 시작 위치 도달
    {
        gRemainL = gRemainR = (avg < gTarget) ? (gTarget - avg) : 1; // 남은 거리를 좌우 같은 스텝으로 감속
        // 감속 구간에도 직진 보정 유지
        gRunMode = FALSE; // 구간 주행 전환
        gTarget = 0; // 목표 해제
    }
}

void MotorRunForward(void) // 가속 후 연속 직진 시작 함수
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 설정 중 인터럽트 차단
    StartMove(gRampRun, ACCEL_STEPS, DIR_FWD, DIR_FWD, RUN_INFINITE); // 직진 가속 테이블로 출발
    gRunMode = TRUE; // 연속 직진 설정 (남은 스텝 감소 없음)
    gAdjOn = TRUE; // 직진 보정 허용
    SREG = sreg; // 인터럽트 상태 복구
}

void MotorStopSmooth(void) // 연속 직진 감속 정지 함수
{
    uint16_t rL, rR; // 좌우 속도 단계 변수
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 설정 중 인터럽트 차단
    if (gRunMode) // 연속 직진 중일 때만 실행
    {
        rL = (gDoneL < gRampLen) ? gDoneL : (gRampLen - 1); // 왼쪽 현재 속도 단계 계산
        rR = (gDoneR < gRampLen) ? gDoneR : (gRampLen - 1); // 오른쪽 현재 속도 단계 계산
        gRemainL = rL + 1; // 현재 속도부터 감속하도록 남은 스텝 설정
        gRemainR = rR + 1; // 현재 속도부터 감속하도록 남은 스텝 설정
        gAdjL = gAdjR = 0; // 감속 구간 보정 해제
        gRunMode = FALSE; // 구간 주행 전환
        gTarget = 0; // 보정 직진 목표 해제
    }
    SREG = sreg; // 인터럽트 상태 복구
}

void MotorStopIn(uint16_t steps) // 직진 중 지정 스텝 이내 감속 정지 함수
{
    uint16_t rL, rR, nL, nR; // 좌우 속도 단계, 정지 스텝 수 변수
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 설정 중 인터럽트 차단
    if (gRemainL != 0 || gRemainR != 0) // 주행 중일 때만 실행
    {
        rL = (gDoneL < gRampLen) ? gDoneL : (gRampLen - 1); // 왼쪽 현재 속도 단계 계산
        rR = (gDoneR < gRampLen) ? gDoneR : (gRampLen - 1); // 오른쪽 현재 속도 단계 계산
        nL = (steps < rL + 1) ? steps : (rL + 1); // 왼쪽 지정 스텝 이내 정지 스텝 계산
        nR = (steps < rR + 1) ? steps : (rR + 1); // 오른쪽 지정 스텝 이내 정지 스텝 계산
        if (!gRunMode) // 감속 중일 때
        {
            if (nL > gRemainL) nL = gRemainL; // 원래 남은 스텝 초과 방지
            if (nR > gRemainR) nR = gRemainR; // 원래 남은 스텝 초과 방지
        }
        gRemainL = nL; // 왼쪽 남은 스텝 설정
        gRemainR = nR; // 오른쪽 남은 스텝 설정
        // 감속 구간에도 직진 보정 유지
        gRunMode = FALSE; // 구간 주행 전환
        gTarget = 0; // 보정 직진 목표 해제
    }
    SREG = sreg; // 인터럽트 상태 복구
}

void MotorSetAdjust(int16_t adjL, int16_t adjR) // 좌우 속도 보정량 설정 함수
{
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 16비트 쓰기 중 인터럽트 차단
    if (gAdjOn) { gAdjL = adjL; gAdjR = adjR; } // 연속 직진 시작부터 정지까지 보정량 적용 (감속 구간 포함)
    SREG = sreg; // 인터럽트 상태 복구
}

ISR(TIMER1_OVF_vect) // 왼쪽 모터 1스텝 구동 인터럽트 루틴
{
    if (gRemainL == 0) { TCCR1B = 0x00; return; } // 완료 시 타이머 정지
    TCNT1 = RampReload(gDoneL, gRemainL) + gAdjL; // 다음 스텝 주기 설정 (보정량 반영)
    gIdxL += gDirL; // 상 인덱스 이동
    if (gIdxL >= PHASE_N) gIdxL = 0; // 정방향 순환
    else if (gIdxL < 0) gIdxL = PHASE_N - 1; // 역방향 순환
    PORTD = (PORTD & 0x0F) | (rotateL[gIdxL] << 4); // 왼쪽 모터 상 출력
    if (gDoneL < RUN_INFINITE) gDoneL++; // 구동 스텝 수 증가
    if (gRunMode) CheckTarget(); // 보정 직진 감속 시작 확인
    if (gRunMode) return; // 연속 직진 시 남은 스텝 유지
    if (--gRemainL == 0) TCCR1B = 0x00; // 목표 도달 시 정지
}

ISR(TIMER3_OVF_vect) // 오른쪽 모터 1스텝 구동 인터럽트 루틴
{
    if (gRemainR == 0) { TCCR3B = 0x00; return; } // 완료 시 타이머 정지
    TCNT3 = RampReload(gDoneR, gRemainR) + gAdjR; // 다음 스텝 주기 설정 (보정량 반영)
    gIdxR += gDirR; // 상 인덱스 이동
    if (gIdxR >= PHASE_N) gIdxR = 0; // 정방향 순환
    else if (gIdxR < 0) gIdxR = PHASE_N - 1; // 역방향 순환
    PORTE = (PORTE & 0x0F) | (rotateR[gIdxR] << 4); // 오른쪽 모터 상 출력
    if (gDoneR < RUN_INFINITE) gDoneR++; // 구동 스텝 수 증가
    if (gRunMode) CheckTarget(); // 보정 직진 감속 시작 확인
    if (gRunMode) return; // 연속 직진 시 남은 스텝 유지
    if (--gRemainR == 0) TCCR3B = 0x00; // 목표 도달 시 정지
}
