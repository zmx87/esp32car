#ifndef __Tracing_H
#define __Tracing_H

#include "config.h"

void Track_Init(void);                
int Get_State(uint16_t choice);
uint16_t Track_ReadRaw(uint16_t choice);   /* 读原始值：ADC模式0..4095，数字模式0/1 */
uint8_t Track_GetRaw4(void);               /* 4路原始状态字节：bit0=最左..bit3=最右，1=黑底 0=压白线（每帧缓存） */

/* ===== I2C 4路循迹模块（Hiwonder Line Follower 4ch）软件 I2C 驱动 ===== */
#if (TRACK_I2C_MODE != 0)
void Track_I2C_Init(void);                          /* PB10=SCL PB11=SDA 开漏 */
uint8_t Track_I2C_ScanAddr(uint8_t addr7);          /* 扫描地址是否 ACK：0=有应答 */
uint8_t Track_I2C_ReadByte(uint8_t addr7, uint8_t *out); /* 读1字节(纯读)：1=成功 */
uint8_t Track_I2C_ReadAfterAddr(uint8_t addr7, uint8_t *out); /* 写地址后直接读：1=成功 */
uint8_t Track_I2C_ReadReg(uint8_t addr7, uint8_t reg, uint8_t *out); /* 指定寄存器读：1=成功 */
uint8_t Track_I2C_GetState(void);                   /* 读 reg01 状态字节，bit0~3 对应 4 路 */
void Track_Refresh(void);                           /* 每帧开头刷新一次 I2C 缓存，供 Get_State 读 */
#endif

#endif
