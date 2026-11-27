#include "stm32f10x.h"
#include "HCSR04.h"
#include "Delay.h"
#include "tick.h"

/* 超声波测距 —— 厂家原理 + 非阻塞改造
 * 厂家原理（5-超声波避障/HCSR04.c + Timer.c）：
 *   Trig 发 15us 高脉冲；Echo 变高后，TIM2 每 100us 中断一次并在 Echo 为高时 Time++；
 *   高电平宽度 = 距离*2/声速，故 距离(cm) = Time * 1.7。
 * 本版改造：厂家 HCSR04_GetValue() 内部 Delay_ms(100) 会阻塞主循环，
 *   竞赛状态机禁止阻塞，故改为"触发 + millis() 超时轮询"，中断只负责累计数。 */

#define HCSR04_TIMEOUT_MS   40u      /* 4m 回波约 23.5ms，留足余量 */

static volatile uint16_t s_echo_cnt = 0;   /* TIM2 100us 中断在 Echo 高电平期间累加 */
static volatile uint8_t  s_measuring = 0;  /* 1=本次测距进行中 */
static uint32_t          s_trig_ms = 0;    /* 触发时刻 */
static uint16_t          s_distance = 0;   /* 最近一次有效距离(cm)，0=无回波 */
static uint8_t           s_pending = 0;    /* 1=有新结果待主循环取走（一次性） */

/* TIM2: 72MHz / 7200 = 10kHz -> 100us 中断（与厂家 Timer.c 完全一致） */
void HCSR04_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(Trig_RCC | Echo_RCC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* Trig 推挽输出 */
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin = Trig_Pin;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(Trig_Port, &gpio);

    /* Echo 下拉输入（厂家用 IPD） */
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    gpio.GPIO_Pin = Echo_Pin;
    GPIO_Init(Echo_Port, &gpio);

    GPIO_ResetBits(Trig_Port, Trig_Pin);   /* Trig 保持低 */

    /* TIM2 时基：PSC=0, ARR=7199 -> 100us */
    TIM_InternalClockConfig(TIM2);
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Period = 7199;
    tim.TIM_Prescaler = 0;
    tim.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &tim);

    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    /* 优先级低于 TIM1 系统节拍（TIM1 抢0/子0），保证 millis() 精确 */
    nvic.NVIC_IRQChannel = TIM2_IRQn;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority = 2;
    NVIC_Init(&nvic);

    s_echo_cnt = 0;
    s_measuring = 0;
    s_distance = 0;
    s_pending = 0;
    TIM_Cmd(TIM2, ENABLE);
}

void HCSR04_Trigger(void)
{
    if (s_measuring)
    {
        return;                       /* 上一次未测完，忽略重复触发 */
    }
    s_echo_cnt = 0;
    s_distance = 0;
    s_pending = 0;
    s_trig_ms = millis();
    s_measuring = 1;

    GPIO_SetBits(Trig_Port, Trig_Pin);
    Delay_us(15);                     /* 厂家 45us；HC-SR04 要求 >=10us，15us 足够 */
    GPIO_ResetBits(Trig_Port, Trig_Pin);
}

uint8_t HCSR04_IsMeasuring(void)
{
    return s_measuring;
}

uint8_t HCSR04_IsReady(void)
{
    uint16_t cnt;

    if (s_measuring)
    {
        if ((millis() - s_trig_ms) < HCSR04_TIMEOUT_MS)
        {
            return 0;                 /* 回波未结束 */
        }
        /* 超时：锁定本次计数并换算距离。cnt=0 表示无回波 -> 距离 0 */
        cnt = s_echo_cnt;
        s_measuring = 0;
        if (cnt == 0)
        {
            s_distance = 0;
        }
        else
        {
            uint32_t cm = (uint32_t)cnt * 17u / 10u;   /* cnt * 1.7 cm */
            if (cm > 400u) { cm = 0u; }                /* 超量程判无效 */
            s_distance = (uint16_t)cm;
        }
        s_pending = 1;                /* 标记有新结果，等主循环取走 */
    }
    /* 一次性消费：取走后清标志，避免同一结果在后续循环被重复计数 */
    if (s_pending)
    {
        s_pending = 0;
        return 1;
    }
    return 0;
}

uint16_t HCSR04_GetValue(void)
{
    return s_distance;
}

void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
    {
        /* 与厂家一致：仅在 Echo 为高时累加，累计 100us 个数即回波宽度 */
        if (s_measuring && GPIO_ReadInputDataBit(Echo_Port, Echo_Pin))
        {
            if (s_echo_cnt < 40000)
            {
                s_echo_cnt++;
            }
        }
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}
