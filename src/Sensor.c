// Sensor.c

#define F_CPU 16000000UL // CPU 클럭 16MHz 정의
#include <avr/io.h>
#include <util/delay.h>
#include "Sensor.h"

static unsigned int read_adc(uint8_t ch) // 지정 채널 A/D 변환값 반환 함수
{
    ADMUX = ADC_VREF_TYPE | (ch & 0x07); // 변환 채널 선택
    _delay_us(10); // 입력 안정화 대기
    ADCSRA |= (1 << ADSC); // 변환 시작
    while (ADCSRA & (1 << ADSC)); // 변환 완료 대기
    return ADCW; // 10bit 변환값 반환
}

void InitializeSensor(void) // 발광/수광 핀 및 ADC 초기화 함수
{
    DDRB |= (1 << 5) | (1 << 6) | (1 << 7); // 발광 PB5~7 출력 설정
    PORTB &= ~((1 << 5) | (1 << 6) | (1 << 7)); // 발광 센서 소등
    DDRF &= ~((1 << 0) | (1 << 1) | (1 << 2)); // 수광 PF0~2 입력 설정
    PORTF &= ~((1 << 0) | (1 << 1) | (1 << 2)); // 내부 풀업 비활성화
    ADMUX = ADC_VREF_TYPE; // 기준전압 AVCC 설정
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // ADC 활성화, 125kHz 설정
}

unsigned int readSensor(uint8_t si) // 선택 센서 ADC 값 반환 함수
{
    unsigned int ret = 0; // 변환 결과 저장 변수
    switch (si) // 선택 센서별 측정
    {
    case FRONT_SENSOR: // 정면 센서
        PORTB |= (1 << 5); // 정면 발광 점등
        _delay_us(50); // 발광 안정화 대기
        ret = read_adc(0); // PF0 변환값 저장
        PORTB &= ~(1 << 5); // 정면 발광 소등
        break;
    case LEFT_SENSOR: // 좌측 센서
        PORTB |= (1 << 6); // 좌측 발광 점등
        _delay_us(50); // 발광 안정화 대기
        ret = read_adc(1); // PF1 변환값 저장
        PORTB &= ~(1 << 6); // 좌측 발광 소등
        break;
    case RIGHT_SENSOR: // 우측 센서
        PORTB |= (1 << 7); // 우측 발광 점등
        _delay_us(50); // 발광 안정화 대기
        ret = read_adc(2); // PF2 변환값 저장
        PORTB &= ~(1 << 7); // 우측 발광 소등
        break;
    }
    return ret; // 변환 결과 반환
}

uint8_t ReadWall(void) // 좌/정면/우 벽 유무 비트 반환 함수
{
    uint8_t wall = 0; // 벽 감지 결과 초기화
    if (readSensor(LEFT_SENSOR) > TH_LEFT) wall |= WALL_LEFT; // 좌측 벽 판단
    if (readSensor(FRONT_SENSOR) > TH_FRONT) wall |= WALL_FRONT; // 정면 벽 판단
    if (readSensor(RIGHT_SENSOR) > TH_RIGHT) wall |= WALL_RIGHT; // 우측 벽 판단
    return wall; // 벽 감지 결과 반환
}

void UART1_Init(void) // UART1 송신 초기화 함수
{
    UBRR1H = 0; // 보율 상위 비트 초기화
    UBRR1L = 103; // 9600bps 설정
    UCSR1B = (1 << TXEN1); // 송신 기능 활성화
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10); // 8N1 설정
}

void UART1_Transmit(char data) // 한 글자 전송 함수
{
    while (!(UCSR1A & (1 << UDRE1))); // 송신 버퍼 비움 대기
    UDR1 = data; // 한 글자 전송
}

void UART1_SendString(const char *str) // 문자열 전송 함수
{
    while (*str) UART1_Transmit(*str++); // 문자열 순차 전송
}
