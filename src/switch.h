// switch.h

#ifndef _SWITCH_H_
#define _SWITCH_H_

#include <stdint.h>

#ifndef TRUE
#define TRUE 1 // 논리값 참 정의
#endif
#ifndef FALSE
#define FALSE 0 // 논리값 거짓 정의
#endif

#define SW_DEBOUNCE_MS 30 // 채터링 무시 시간 정의

void InitializeSwitch(void); // 스위치 외부 인터럽트 초기화 함수
char SW1(void); // 1번 스위치 눌림 여부 반환 및 초기화 함수
char SW2(void); // 2번 스위치 눌림 여부 반환 및 초기화 함수

#endif
