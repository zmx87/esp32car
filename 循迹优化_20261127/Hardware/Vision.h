#ifndef __VISION_H
#define __VISION_H

#include "stm32f10x.h"

/* ESP32-CAM -> STM32：AA 55 id conf checksum，115200 8N1，约 10 Hz */
void Vision_Init(void);

/* 主循环调用：帧解码 + 多帧确认 + 边沿触发/冷却，产生有效标志事件 */
void Vision_Process(void);

/* 取一个已确认的标志事件。返回 1 表示 id 有效，0 表示无事件 */
uint8_t Vision_PollEvent(uint8_t *id);

/* 调试用：最近一帧的原始 id / 置信度 / 累计帧序号 */
uint8_t Vision_GetRawId(void);
uint8_t Vision_GetRawConfidence(void);
uint32_t Vision_GetFrameCount(void);

/* 诊断用：最近一次收到完整帧来自哪一路串口（1/2/3；0=还没收到） */
uint8_t Vision_GetRxPort(void);

/* 三路全监听诊断用：各路累计字节数 / 完整帧数 */
uint32_t Vision_GetPortBytes(uint8_t port);
uint32_t Vision_GetPortFrames(uint8_t port);

#endif
