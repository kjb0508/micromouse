// SysTick.c

#include <avr/io.h>
#include <avr/interrupt.h>
#include "SysTick.h"

static volatile uint32_t gMillis = 0; // 1ms 단위 경과 시간 변수

void InitializeSysTick(void) // Timer0 CTC 1ms 초기화 함수
{
    TCCR0 = (1 << WGM01) | (1 << CS02); // CTC Mode, Prescaler 64 설정
    OCR0 = 249; // 250회 계수 시 1ms 설정
    TCNT0 = 0; // 카운터 초기화
    TIMSK |= (1 << OCIE0); // Compare Match 인터럽트 허용
}

uint32_t Millis(void) // 경과 시간(ms) 반환 함수
{
    uint32_t ms; // 경과 시간 복사 변수
    uint8_t sreg = SREG; // 인터럽트 상태 저장
    cli(); // 32비트 읽기 중 인터럽트 차단
    ms = gMillis; // 경과 시간 복사
    SREG = sreg; // 인터럽트 상태 복구
    return ms; // 경과 시간 반환
}

ISR(TIMER0_COMP_vect) // 1ms 주기 인터럽트 루틴
{
    gMillis++; // 경과 시간 1 증가
}
