#ifndef __TICK_H
#define __TICK_H

#include "stm32f10x.h"

/* TIM1 提供 1 ms 时基，主循环用它做非阻塞计时（不占用 SysTick） */
void Tick_Init(void);
uint32_t millis(void);
void Delay_NonBlock(uint32_t ms);   /* 预留：主循环禁止使用阻塞 Delay_ms */

#endif
