#ifndef __HCSR04_H
#define __HCSR04_H

#include "stm32f10x.h"
#include "config.h"

/* 引脚与厂家"5-超声波避障"完全一致：Trig=PA0 / Echo=PA1 / TIM2。
 * 循迹线已改回 PC13/14/15，PA0/PA1 不再被循迹占用。 */
#define Trig_Port       GPIOA
#define Trig_Pin        GPIO_Pin_0
#define Trig_RCC        RCC_APB2Periph_GPIOA

#define Echo_Port       GPIOA
#define Echo_Pin        GPIO_Pin_1
#define Echo_RCC        RCC_APB2Periph_GPIOA

/* 初始化：Trig 推挽输出、Echo 下拉输入；TIM2 100us 时基，仅在 Echo 高电平时累加脉冲数。
 * 厂家在 HCSR04_Start() 里每次重开定时器，本版改为一次性初始化，避免污染主循环节拍。 */
void HCSR04_Init(void);

/* 非阻塞触发一次测距：拉高 Trig 15us 后拉低，清计数。调用后不等待回波。 */
void HCSR04_Trigger(void);

/* 1=本次测距进行中（回波未收完）；主循环据此决定是否触发下一次。 */
uint8_t HCSR04_IsMeasuring(void);

/* 主循环轮询：返回 1 表示"有一次新的测量结果待取"，读取后该标志自动清除，
 * 保证一次测距只被消费一次；返回 0 表示仍在等或已被取走。不阻塞。 */
uint8_t HCSR04_IsReady(void);

/* 取最近一次测得的距离(cm)，范围 2~400，0=无效/无回波。 */
uint16_t HCSR04_GetValue(void);

#endif
