// Sensor.h

#ifndef _SENSOR_H_
#define _SENSOR_H_
#include <stdint.h>

#define FRONT_SENSOR 0 // 정면 센서 번호 정의 (발광 PB5, 수광 PF0)
#define LEFT_SENSOR 1 // 좌측 센서 번호 정의 (발광 PB6, 수광 PF1)
#define RIGHT_SENSOR 2 // 우측 센서 번호 정의 (발광 PB7, 수광 PF2)

#define ADC_VREF_TYPE 0x40 // 기준전압 AVCC, 오른쪽 정렬 설정값 정의

#define TH_FRONT 600 // 정면 벽 판단 기준값 정의
#define TH_LEFT 600 // 좌측 벽 판단 기준값 정의
#define TH_RIGHT 800 // 우측 벽 판단 기준값 정의

#define WALL_LEFT (1 << 0) // 좌측 벽 비트 정의
#define WALL_FRONT (1 << 1) // 정면 벽 비트 정의
#define WALL_RIGHT (1 << 2) // 우측 벽 비트 정의

void InitializeSensor(void); // 발광/수광 핀 및 ADC 초기화 함수
unsigned int readSensor(uint8_t si); // 선택 센서 ADC 값 반환 함수
uint8_t ReadWall(void); // 좌/정면/우 벽 유무 비트 반환 함수

void UART1_Init(void); // UART1 9600bps 송신 초기화 함수
void UART1_Transmit(char data); // 한 글자 전송 함수
void UART1_SendString(const char *str); // 문자열 전송 함수

#endif
