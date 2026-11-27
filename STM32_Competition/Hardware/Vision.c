#include "stm32f10x.h"
#include "config.h"
#include "tick.h"
#include "Vision.h"

/*
 * ESP32-CAM 视觉串口接收。
 * 引脚/串口由 config.h 的 VISION_UART_ID 一处切换：
 *   1 -> USART1 PA9(TX)/PA10(RX)
 *   2 -> USART2 PA2(TX)/PA3(RX)
 *   3 -> USART3 PB10(TX)/PB11(RX)
 * 帧格式：AA 55 id conf checksum；checksum = (AA+55+id+conf)&0xFF
 */

#if (VISION_UART_ID == 1)
  #define VISION_USART            USART1
  #define VISION_GPIO             GPIOA
  #define VISION_TXPIN            GPIO_Pin_9
  #define VISION_RXPIN            GPIO_Pin_10
  #define VISION_GPIO_RCC         RCC_APB2Periph_GPIOA
  #define VISION_USART_RCC        RCC_APB2Periph_USART1
  #define VISION_IRQN             USART1_IRQn
  #define VISION_USART_RCC_CMD()  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE)
  #define VISION_IRQHANDLER       USART1_IRQHandler
#elif (VISION_UART_ID == 2)
  #define VISION_USART            USART2
  #define VISION_GPIO             GPIOA
  #define VISION_TXPIN            GPIO_Pin_2
  #define VISION_RXPIN            GPIO_Pin_3
  #define VISION_GPIO_RCC         RCC_APB2Periph_GPIOA
  #define VISION_USART_RCC        RCC_APB1Periph_USART2
  #define VISION_IRQN             USART2_IRQn
  #define VISION_USART_RCC_CMD()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE)
  #define VISION_IRQHANDLER       USART2_IRQHandler
#elif (VISION_UART_ID == 3)
  #define VISION_USART            USART3
  #define VISION_GPIO             GPIOB
  #define VISION_TXPIN            GPIO_Pin_10
  #define VISION_RXPIN            GPIO_Pin_11
  #define VISION_GPIO_RCC         RCC_APB2Periph_GPIOB
  #define VISION_USART_RCC        RCC_APB1Periph_USART3
  #define VISION_IRQN             USART3_IRQn
  #define VISION_USART_RCC_CMD()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE)
  #define VISION_IRQHANDLER       USART3_IRQHandler
#else
  #error "VISION_UART_ID must be 1, 2 or 3"
#endif

/* ---------------- 中断接收状态 ---------------- */
static volatile uint8_t  s_rx_state = 0;
static volatile uint8_t  s_rx_idx = 0;
static volatile uint8_t  s_rx_frame[VISION_FRAME_LEN];
static volatile uint8_t  s_raw_id = 0;
static volatile uint8_t  s_raw_conf = 0;
static volatile uint32_t s_frame_seq = 0;
/* 双串口诊断：记录最近一次收到完整帧来自哪一路（1=USART2, 3=USART3, 0=未收到） */
static volatile uint8_t  s_rx_port = 0;

/* ---------------- 事件判定状态 ---------------- */
static uint8_t   s_stable_id = 0;
static uint8_t   s_stable_cnt = 0;
static uint8_t   s_armed = 1;
static uint8_t   s_last_id = 0;
static uint32_t  s_last_time[9];
static uint32_t  s_seen_seq = 0;

static uint8_t   s_queue[VISION_EVENT_QUEUE_SIZE];
static uint8_t   s_queue_head = 0;
static uint8_t   s_queue_tail = 0;

/* 初始化指定 USART 的 RX（波特率=VISION_BAUD），TX 仅置 AF_PP 不用。
 * usartRcc: USART 外设时钟位（APB1 或 APB2 域，由 apb2 指定）
 * gpioRcc : GPIO 端口时钟位（GPIOA/GPIOB，均在 APB2 域） */
static void Vision_InitUart(USART_TypeDef *usart, GPIO_TypeDef *gpio,
                            uint16_t txpin, uint16_t rxpin,
                            uint32_t usartRcc, uint8_t apb2, uint32_t gpioRcc,
                            uint8_t irqn, uint8_t preemption, uint8_t sub)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    if (apb2) { RCC_APB2PeriphClockCmd(usartRcc, ENABLE); }
    else      { RCC_APB1PeriphClockCmd(usartRcc, ENABLE); }
    RCC_APB2PeriphClockCmd(gpioRcc, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = txpin;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(gpio, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = rxpin;
    GPIO_Init(gpio, &GPIO_InitStructure);

    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = VISION_BAUD;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx;
    USART_Init(usart, &USART_InitStructure);

    USART_ITConfig(usart, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = irqn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = preemption;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = sub;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(usart, ENABLE);
}

void Vision_Init(void)
{
#if (VISION_SCAN_ALL != 0)
    /* 诊断：三路全开。USART1 的 PA9 由 DiagUart 用作打印 TX；这里只关心 PA10 的 RX，
     * USART1 外设的 TX/RX 共用初始化一次即可（波特率同为 VISION_BAUD=115200）。 */
    Vision_InitUart(USART1, GPIOA, GPIO_Pin_9, GPIO_Pin_10,
                    RCC_APB2Periph_USART1, 1, RCC_APB2Periph_GPIOA, USART1_IRQn, 1, 2);
    Vision_InitUart(USART2, GPIOA, GPIO_Pin_2, GPIO_Pin_3,
                    RCC_APB1Periph_USART2, 0, RCC_APB2Periph_GPIOA, USART2_IRQn, 1, 3);
    Vision_InitUart(USART3, GPIOB, GPIO_Pin_10, GPIO_Pin_11,
                    RCC_APB1Periph_USART3, 0, RCC_APB2Periph_GPIOB, USART3_IRQn, 1, 4);
#else
    /* 正常：只监听 VISION_UART_ID 指定的一路 */
    Vision_InitUart(VISION_USART, VISION_GPIO, VISION_TXPIN, VISION_RXPIN,
                    VISION_USART_RCC, (VISION_UART_ID == 1) ? 1 : 0, VISION_GPIO_RCC,
                    VISION_IRQN, 1, 2);
#endif
}

/* 串口字节解析：仅在中断里做最少工作，不做浮点/延时
 * port: 来源串口号（1=USART1,2=USART2,3=USART3），仅诊断时记录用 */
#if (VISION_SCAN_ALL == 0)
static void Vision_ParseByte(uint8_t d, uint8_t port)
{
    (void)port;
    uint8_t sum;

    if (s_rx_state == 0)
    {
        if (d == VISION_HEAD1)
        {
            s_rx_idx = 0;
            s_rx_state = 1;
        }
    }
    else if (s_rx_state == 1)
    {
        if (d == VISION_HEAD2)
        {
            s_rx_state = 2;
        }
        else if (d == VISION_HEAD1)
        {
            s_rx_idx = 0;
        }
        else
        {
            s_rx_state = 0;
        }
    }
    else if (s_rx_state == 2)
    {
        s_rx_frame[0] = d;                   /* id */
        s_rx_state = 3;
    }
    else if (s_rx_state == 3)
    {
        s_rx_frame[1] = d;                   /* confidence */
        s_rx_state = 4;
    }
    else
    {
        sum = (uint8_t)(VISION_HEAD1 + VISION_HEAD2 + s_rx_frame[0] + s_rx_frame[1]);
        if (d == sum)
        {
            s_raw_id = s_rx_frame[0];
            s_raw_conf = s_rx_frame[1];
            s_frame_seq++;
            s_rx_port = port;                  /* 记录来自哪一路串口 */
        }
        s_rx_state = 0;
        s_rx_idx = 0;
    }
}
#endif /* VISION_SCAN_ALL */

#if (VISION_SCAN_ALL == 0)
void VISION_IRQHANDLER(void)
{
    uint8_t d;
    if (USART_GetITStatus(VISION_USART, USART_IT_RXNE) == SET)
    {
        d = (uint8_t)USART_ReceiveData(VISION_USART);
        Vision_ParseByte(d, (uint8_t)VISION_UART_ID);
        USART_ClearITPendingBit(VISION_USART, USART_IT_RXNE);
    }
}
#endif /* VISION_SCAN_ALL */

#if (VISION_SCAN_ALL != 0)
/* 三串口全监听诊断：每路独立状态机 + 字节数/完整帧数统计。
 * 目的：区分"ESP32 根本没发帧"与"发了帧但接错脚"。
 *   某路 bytes>0 但 frames=0  -> 该路有字节但帧头/校验对不上（波特率错或干扰）
 *   某路 frames>0             -> 就是这一路，端口号=接线号
 *   三路 bytes 全 0           -> ESP32 完全没发（供电/摄像头/程序问题） */
typedef struct
{
    volatile uint8_t  state;
    volatile uint8_t  frame[VISION_FRAME_LEN];
    volatile uint32_t bytes;
    volatile uint32_t frames;
} VisionDiagPort;

static volatile VisionDiagPort s_diag[4];   /* 索引 1..3 对应 USART1/2/3 */

static void Vision_ParseDiag(uint8_t d, uint8_t port)
{
    VisionDiagPort *p;
    uint8_t sum;

    if (port < 1 || port > 3) { return; }
    p = (VisionDiagPort *)&s_diag[port];
    p->bytes++;

    if (p->state == 0)      { if (d == VISION_HEAD1) p->state = 1; }
    else if (p->state == 1) { if (d == VISION_HEAD2) p->state = 2; else if (d != VISION_HEAD1) p->state = 0; }
    else if (p->state == 2) { p->frame[0] = d; p->state = 3; }
    else if (p->state == 3) { p->frame[1] = d; p->state = 4; }
    else
    {
        sum = (uint8_t)(VISION_HEAD1 + VISION_HEAD2 + p->frame[0] + p->frame[1]);
        if (d == sum)
        {
            p->frames++;
            /* 同步写进全局，供正式解析/诊断显示用 */
            s_raw_id = p->frame[0];
            s_raw_conf = p->frame[1];
            s_frame_seq++;
            s_rx_port = port;
        }
        p->state = 0;
    }
}

/* 三路各自的中断。注意主串口的中断向量（VISION_IRQHANDLER）在下面已用
 * #if (VISION_SCAN_ALL == 0) 包住，不会与这里重复定义。 */
void USART1_IRQHandler(void)
{
    uint8_t d;
    if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
    {
        d = (uint8_t)USART_ReceiveData(USART1);
        Vision_ParseDiag(d, 1);
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}
void USART2_IRQHandler(void)
{
    uint8_t d;
    if (USART_GetITStatus(USART2, USART_IT_RXNE) == SET)
    {
        d = (uint8_t)USART_ReceiveData(USART2);
        Vision_ParseDiag(d, 2);
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}
void USART3_IRQHandler(void)
{
    uint8_t d;
    if (USART_GetITStatus(USART3, USART_IT_RXNE) == SET)
    {
        d = (uint8_t)USART_ReceiveData(USART3);
        Vision_ParseDiag(d, 3);
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
}

uint32_t Vision_GetPortBytes(uint8_t port)  { return (port >= 1 && port <= 3) ? s_diag[port].bytes  : 0; }
uint32_t Vision_GetPortFrames(uint8_t port) { return (port >= 1 && port <= 3) ? s_diag[port].frames : 0; }
#endif /* VISION_SCAN_ALL */


static void Vision_PushEvent(uint8_t id)
{
    uint8_t next = (uint8_t)((s_queue_head + 1) % VISION_EVENT_QUEUE_SIZE);
    if (next != s_queue_tail)
    {
        s_queue[s_queue_head] = id;
        s_queue_head = next;
    }
}

void Vision_Process(void)
{
    uint8_t id;
    uint8_t conf;
    uint32_t seq;
    uint32_t now;

    seq = s_frame_seq;
    if (seq == s_seen_seq)
    {
        /* 无新帧：绝不能把 id 当 0 处理。主循环 1 kHz 而视觉帧仅 10 Hz，
         * 若此处清稳定计数，两次帧之间的约 100 次空转会让“连续 N 帧”永远达不到。 */
        return;
    }
    s_seen_seq = seq;
    id = s_raw_id;
    conf = s_raw_conf;

    now = millis();

    if ((id >= 1) && (id <= 8) && (conf >= VISION_CONF_MIN))
    {
        if (s_stable_id == id)
        {
            if (s_stable_cnt < 255)
            {
                s_stable_cnt++;
            }
        }
        else
        {
            s_stable_id = id;
            s_stable_cnt = 1;
            s_armed = 1;                 /* 不同 id 直接重新武装 */
        }

        if ((s_stable_cnt >= VISION_STABLE_FRAMES) && s_armed)
        {
            if ((s_last_id != id) || ((now - s_last_time[id]) >= VISION_COOLDOWN_MS))
            {
                Vision_PushEvent(id);
                s_armed = 0;             /* 必须经过 id=0 或不同 id 才再次触发 */
                s_last_id = id;
                s_last_time[id] = now;
            }
        }
    }
    else
    {
        s_stable_id = 0;
        s_stable_cnt = 0;
        s_armed = 1;                     /* id=0 重新武装 */
    }
}

uint8_t Vision_PollEvent(uint8_t *id)
{
    if (s_queue_tail == s_queue_head)
    {
        return 0;
    }
    *id = s_queue[s_queue_tail];
    s_queue_tail = (uint8_t)((s_queue_tail + 1) % VISION_EVENT_QUEUE_SIZE);
    return 1;
}

uint8_t Vision_GetRawId(void)
{
    return s_raw_id;
}

uint8_t Vision_GetRawConfidence(void)
{
    return s_raw_conf;
}

uint32_t Vision_GetFrameCount(void)
{
    return s_frame_seq;
}

uint8_t Vision_GetRxPort(void)
{
    return (uint8_t)s_rx_port;
}
