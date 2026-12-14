// switch.c

#include <avr/io.h>
#include <avr/interrupt.h>
#include "switch.h"
#include "SysTick.h"

static volatile char gSW1 = FALSE, gSW2 = FALSE; // 스위치 눌림 여부 저장 변수
static volatile uint32_t gLast1 = 0, gLast2 = 0; // 직전 눌림 시각 저장 변수

void InitializeSwitch(void) // 스위치 외부 인터럽트 초기화 함수
{
    DDRD &= ~((1 << DDD0) | (1 << DDD1)); // PD0, PD1 입력 설정
    PORTD |= ((1 << PORTD0) | (1 << PORTD1)); // 내부 풀업 활성화
    EICRA |= ((1 << ISC01) | (1 << ISC11)); // INT0, INT1 Falling Edge 설정
    EICRA &= ~((1 << ISC00) | (1 << ISC10)); // 나머지 트리거 비트 초기화
    EIMSK |= ((1 << INT0) | (1 << INT1)); // INT0, INT1 활성화
    gSW1 = gSW2 = FALSE; // 눌림 상태 초기화
}

char SW1(void) { char r = gSW1; gSW1 = FALSE; return r; } // 1번 눌림 상태 반환 후 초기화
char SW2(void) { char r = gSW2; gSW2 = FALSE; return r; } // 2번 눌림 상태 반환 후 초기화

ISR(INT0_vect) // 1번 스위치 인터럽트 루틴
{
    uint32_t now = Millis(); // 현재 시각 저장
    if (now - gLast1 >= SW_DEBOUNCE_MS) // 30ms 이상 간격 입력만 인정
    {
        gLast1 = now; // 눌림 시각 갱신
        gSW1 = TRUE; // 1번 눌림 표시
    }
}

ISR(INT1_vect) // 2번 스위치 인터럽트 루틴
{
    uint32_t now = Millis(); // 현재 시각 저장
    if (now - gLast2 >= SW_DEBOUNCE_MS) // 30ms 이상 간격 입력만 인정
    {
        gLast2 = now; // 눌림 시각 갱신
        gSW2 = TRUE; // 2번 눌림 표시
    }
}
