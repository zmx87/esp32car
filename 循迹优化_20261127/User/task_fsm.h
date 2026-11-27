#ifndef __TASK_FSM_H
#define __TASK_FSM_H

#include "stm32f10x.h"

/* 动作状态机：事件驱动，禁止长延时阻塞 */
void TaskFSM_Init(void);
void TaskFSM_OnSign(uint8_t id);
void TaskFSM_Update(void);
uint8_t TaskFSM_IsFinished(void);
uint8_t TaskFSM_GetState(void);

#endif
