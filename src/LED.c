// LED.c

#include <avr/io.h>
#include "LED.h"

void InitializeLED(void) // LED 핀 초기화 함수
{
    DDRF |= LED_ALL; // PF4~7 출력 설정
    PORTF |= LED_ALL; // 전체 소등 (Active-Low)
}

void LED_ON(unsigned char nLED) // 지정 LED 점등 함수
{
    PORTF &= ~(nLED & LED_ALL); // 해당 비트 Low 출력
}

void LED_OFF(unsigned char nLED) // 지정 LED 소등 함수
{
    PORTF |= (nLED & LED_ALL); // 해당 비트 High 출력
}
