// SysTick.h

#ifndef _SYSTICK_H_
#define _SYSTICK_H_

#include <stdint.h>

void InitializeSysTick(void); // Timer0 CTC 1ms 초기화 함수
uint32_t Millis(void); // 경과 시간(ms) 반환 함수

#endif
