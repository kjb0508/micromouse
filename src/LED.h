// LED.h

#ifndef _LED_H_
#define _LED_H_

#define LED1 0x10 // PORTF.4 LED1 비트마스크 정의
#define LED2 0x20 // PORTF.5 LED2 비트마스크 정의
#define LED3 0x40 // PORTF.6 LED3 비트마스크 정의
#define LED4 0x80 // PORTF.7 LED4 비트마스크 정의
#define LED_ALL (LED1 | LED2 | LED3 | LED4) // LED 전체 비트마스크 정의

void InitializeLED(void); // LED 핀 초기화 함수
void LED_ON(unsigned char nLED); // 지정 LED 점등 함수
void LED_OFF(unsigned char nLED); // 지정 LED 소등 함수

#endif
