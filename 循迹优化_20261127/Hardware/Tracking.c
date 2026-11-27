/* 循迹传感器驱动
 * TRACK_I2C_MODE=1：Hiwonder Line Follower 4ch，软件 I2C PB10/PB11（当前新模块）
 * TRACK_ADC_MODE=1：AOUT 模拟电压 -> ADC1（旧 3 路模拟模块）
 * 二者皆 0：数字 GPIO 高低电平（旧 3 路数字模块）
 */
#include "stm32f10x.h"
#include "Tracking.h"
#include "config.h"
#include "Delay.h"

#if (TRACK_I2C_MODE != 0)
/* ==================== Hiwonder 4路循迹 软件I2C ====================
 * 引脚：PB10=SCL, PB11=SDA（I2C2 硬件脚，此处用软件模拟，抗锁死）
 * 开漏输出 + 模块侧上拉到 5V；PB10/PB11 为 5V 容忍脚。
 * 地址/位定义由 TRACK_I2C_ADDR 与 TRACK_I2C_REG 在 config.h 配置，
 * 诊断版先扫描确认后再定。 */
#define I2C_SCL_PORT   GPIOB
#define I2C_SCL_PIN    GPIO_Pin_10
#define I2C_SDA_PORT   GPIOB
#define I2C_SDA_PIN    GPIO_Pin_11

/* ★修复(2026-11-27)：原宏误改 PB10(SCL) 的 CRH 位[11:8]，把时钟线切成输入致 I2C 失败。
 * SDA=PB11，模式位在 CRH[15:12]。开漏输出=0x7，浮空输入=0x4。 */
#define SDA_OUT()      { I2C_SDA_PORT->CRH &= 0xFFFF0FFF; I2C_SDA_PORT->CRH |= 0x00007000; } /* PB11 开漏输出 50MHz */
#define SDA_IN()       { I2C_SDA_PORT->CRH &= 0xFFFF0FFF; I2C_SDA_PORT->CRH |= 0x00004000; } /* PB11 浮空输入(外部上拉) */
#define SCL_HI()       GPIO_SetBits(I2C_SCL_PORT, I2C_SCL_PIN)
#define SCL_LO()       GPIO_ResetBits(I2C_SCL_PORT, I2C_SCL_PIN)
#define SDA_HI()       GPIO_SetBits(I2C_SDA_PORT, I2C_SDA_PIN)
#define SDA_LO()       GPIO_ResetBits(I2C_SDA_PORT, I2C_SDA_PIN)
#define SDA_READ()     (GPIO_ReadInputDataBit(I2C_SDA_PORT, I2C_SDA_PIN) ? 1 : 0)

/* 2026-11-27 实测：50us->20us 会导致通信失败(raw全0)，模块对时序敏感，
 * 已回退 50us。真实瓶颈不在I2C速率，而在探头标定(厂家检测距离5~15mm)。 */
static void i2c_delay(void) { Delay_us(50); }

static void i2c_start(void)
{
    SDA_OUT();
    SDA_HI(); SCL_HI(); i2c_delay();
    SDA_LO(); i2c_delay();          /* SCL 高时 SDA 下降沿 = START */
    SCL_LO(); i2c_delay();
}

static void i2c_stop(void)
{
    SDA_OUT();
    SDA_LO(); SCL_LO(); i2c_delay();
    SCL_HI(); i2c_delay();
    SDA_HI(); i2c_delay();          /* SCL 高时 SDA 上升沿 = STOP */
}

/* 写一个字节，返回 0=收到 ACK，1=NACK */
static uint8_t i2c_write_byte(uint8_t d)
{
    uint8_t i, ack;
    SDA_OUT();
    for (i = 0; i < 8; i++)
    {
        if (d & 0x80) SDA_HI(); else SDA_LO();
        i2c_delay();
        SCL_HI(); i2c_delay();
        SCL_LO(); i2c_delay();
        d <<= 1;
    }
    SDA_HI();                       /* 释放 SDA，等从机拉低 ACK */
    SDA_IN();
    i2c_delay();
    SCL_HI(); i2c_delay();
    ack = SDA_READ();
    SCL_LO(); i2c_delay();
    SDA_OUT();
    return ack;
}

/* 读一个字节，ack=0 发 ACK（继续读），ack=1 发 NACK（结束） */
static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i, d = 0;
    SDA_IN();
    for (i = 0; i < 8; i++)
    {
        SCL_HI(); i2c_delay();
        d = (uint8_t)((d << 1) | SDA_READ());
        SCL_LO(); i2c_delay();
    }
    SDA_OUT();
    if (ack) SDA_HI(); else SDA_LO();
    i2c_delay();
    SCL_HI(); i2c_delay();
    SCL_LO(); i2c_delay();
    SDA_HI();
    return d;
}

void Track_I2C_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    g.GPIO_Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_OD;     /* 开漏，靠模块上拉 */
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_SCL_PORT, &g);
    SCL_HI();
    SDA_HI();
    Delay_ms(10);
}

/* 扫描某 7 位地址：返回 0=收到 ACK（设备存在），1=无应答 */
uint8_t Track_I2C_ScanAddr(uint8_t addr7)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write_byte((uint8_t)(addr7 << 1));   /* 写方向 */
    i2c_stop();
    return ack;
}

/* 纯读：START + 地址(R) + 读1字节 + NACK + STOP */
uint8_t Track_I2C_ReadByte(uint8_t addr7, uint8_t *out)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write_byte((uint8_t)((addr7 << 1) | 0x01));
    if (ack != 0) { i2c_stop(); return 0; }        /* 无应答 */
    *out = i2c_read_byte(1);                        /* NACK 结束 */
    i2c_stop();
    return 1;
}

/* 写地址后直接读：START + 地址(W) + (Repeated START) + 地址(R) + 读1字节 (不写寄存器) */
uint8_t Track_I2C_ReadAfterAddr(uint8_t addr7, uint8_t *out)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write_byte((uint8_t)(addr7 << 1));       /* 写方向，无寄存器 */
    if (ack != 0) { i2c_stop(); return 0; }
    i2c_start();                                        /* Repeated START */
    ack = i2c_write_byte((uint8_t)((addr7 << 1) | 0x01));
    if (ack != 0) { i2c_stop(); return 0; }
    *out = i2c_read_byte(1);
    i2c_stop();
    return 1;
}

/* 寄存器读：START + 地址(W) + reg + (Repeated START) + 地址(R) + 读1字节 + NACK + STOP */
uint8_t Track_I2C_ReadReg(uint8_t addr7, uint8_t reg, uint8_t *out)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write_byte((uint8_t)(addr7 << 1));
    if (ack != 0) { i2c_stop(); return 0; }
    i2c_write_byte(reg);                            /* 寄存器地址 */
    i2c_start();                                    /* Repeated START */
    ack = i2c_write_byte((uint8_t)((addr7 << 1) | 0x01));
    if (ack != 0) { i2c_stop(); return 0; }
    *out = i2c_read_byte(1);
    i2c_stop();
    return 1;
}

/* 正式读取 4 路状态。走实测有效的 reg01（TRACK_I2C_REG=0x01）。
 * 不再退回纯读：纯读在本模块返回无效值，退回反而引入错误状态。 */
uint8_t Track_I2C_GetState(void)
{
    uint8_t v = 0;
    if (Track_I2C_ReadReg(TRACK_I2C_ADDR, TRACK_I2C_REG, &v)) return v;
    return 0;
}

/* 单个主循环内 I2C 状态缓存：软件 I2C 读一次约数 ms，状态机一帧要读 3~10 次，
 * 每次都读会把 1kHz 主循环拖垮。由 TaskFSM_Update() 每帧开头调 Track_Refresh()
 * 刷新一次，之后 Get_State() 全部读缓存。 */
static uint8_t s_i2c_state = 0;

void Track_Refresh(void)
{
    s_i2c_state = Track_I2C_GetState();
}

/* 返回每帧缓存的4路原始字节：bit0=最左..bit3=最右，1=黑底(挡住/蓝灯灭)、0=压白线(反光/蓝灯亮)。
 * 供 task_fsm.c 做4路独立加权纠偏——旧版把 b1/b2 用 AND 合成中路会丢失左右偏移信息。 */
uint8_t Track_GetRaw4(void)
{
    return s_i2c_state;
}

/* I2C 模式下 Track_Init / Track_ReadRaw / Get_State 的实现 */
void Track_Init(void)
{
    Track_I2C_Init();
    s_i2c_state = 0;
}

uint16_t Track_ReadRaw(uint16_t choice)
{
    uint8_t s = s_i2c_state;
    uint8_t b0, b1, b2, b3;
    b0 = (uint8_t)(s & 0x01);
    b1 = (uint8_t)((s >> 1) & 0x01);
    b2 = (uint8_t)((s >> 2) & 0x01);
    b3 = (uint8_t)((s >> 3) & 0x01);

    /* 实测位序（从左到右）：bit0=第1格(最左) … bit3=第4格(最右)。
     * 状态机按 3 路(左/中/右)设计，4 路→3 路映射：
     *   左 = bit0，中 = bit1 & bit2，右 = bit3。
     * 中间两路任一路反光(0)即判"中压白线"，居中更稳；最右 bit3 不再闲置。 */
    if (choice < 1) choice = 1;
    if (choice > 3) choice = 3;
    switch (choice)
    {
        case 1: return b0;                    /* 左 */
        case 2: return (uint16_t)(b1 & b2);   /* 中 */
        case 3: return b3;                    /* 右 */
        default: return 0;
    }
}

int Get_State(uint16_t choice)
{
    /* ★实测极性(2026-11-27)：黑纸挡住(蓝灯灭)=1，白线/反光(蓝灯亮)=0。
     * 返回 I2C 原始位（1=黑、0=白）；task_fsm.c 的 Apply_Tracking() 会逐路取反
     * 成 1=压白线。极性链路完整，不要再翻转。 */
    return (int)Track_ReadRaw(choice);
}

#elif (TRACK_ADC_MODE != 0)

/* PA0=IN0(左)  PA1=IN1(中)  PA5=IN5(右) */
static const uint8_t s_adc_ch[3] = {
    (uint8_t)TRACK_ADC_LEFT_CH,
    (uint8_t)TRACK_ADC_MID_CH,
    (uint8_t)TRACK_ADC_RIGHT_CH
};

/* 初始化 ADC1：单通道轮换采样，软件触发，右对齐 */
void Track_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_InitTypeDef  adc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);              /* 72MHz/6 = 12MHz，ADC 上限 14MHz */

    gpio.GPIO_Pin   = TRACK_ADC_LEFT_PIN | TRACK_ADC_MID_PIN | TRACK_ADC_RIGHT_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AIN;               /* 模拟输入 */
    GPIO_Init(TRACK_ADC_PORT, &gpio);

    ADC_DeInit(ADC1);
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;           /* 单通道，逐次切换 */
    adc.ADC_ContinuousConvMode = DISABLE;           /* 软件触发单次转换 */
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &adc);

    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

/* 读某一路原始 ADC 值 0..4095。choice: 1=左 2=中 3=右 */
uint16_t Track_ReadRaw(uint16_t choice)
{
    uint8_t index;
    if (choice < 1) choice = 1;
    if (choice > 3) choice = 3;
    index = (uint8_t)(choice - 1);

    ADC_RegularChannelConfig(ADC1, s_adc_ch[index], 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return (uint16_t)ADC_GetConversionValue(ADC1);
}

/* 返回逻辑值：1=压在线上(白线)，0=黑底。阈值与方向由 config.h 控制 */
int Get_State(uint16_t choice)
{
    uint16_t raw = Track_ReadRaw(choice);
#if (TRACK_ADC_WHITE_HIGH != 0)
    return (raw > TRACK_ADC_THRESHOLD) ? 1 : 0;
#else
    return (raw < TRACK_ADC_THRESHOLD) ? 1 : 0;
#endif
}

#else  /* ===== 数字 GPIO 方式（复用厂家逻辑） ===== */

#define track_left   TRACK_DIG_LEFT_PIN
#define track_middle TRACK_DIG_MID_PIN
#define track_right  TRACK_DIG_RIGHT_PIN

void Track_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(TRACK_DIG_RCC, ENABLE);
    gpio.GPIO_Mode  = GPIO_Mode_IPU;      /* 厂家原版：上拉输入 */
    gpio.GPIO_Pin   = track_left | track_middle | track_right;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(TRACK_DIG_PORT, &gpio);
}

uint16_t Track_ReadRaw(uint16_t choice)
{
    uint16_t get = 0;
    switch (choice)
    {
        case 1: get = GPIO_ReadInputDataBit(TRACK_DIG_PORT, track_left);   break;
        case 2: get = GPIO_ReadInputDataBit(TRACK_DIG_PORT, track_middle); break;
        case 3: get = GPIO_ReadInputDataBit(TRACK_DIG_PORT, track_right);  break;
    }
    return get;
}

int Get_State(uint16_t choice)
{
    return (int)Track_ReadRaw(choice);       /* 1=黑线  0=白(反光) —— 厂家原样 */
}

#endif /* TRACK_I2C_MODE / TRACK_ADC_MODE */
