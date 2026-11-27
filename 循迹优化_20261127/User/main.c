#include "stm32f10x.h"
#include "config.h"
#include "Delay.h"
#include "tick.h"
#include "Servo.h"
#include "PWM_Motor.h"
#include "Tracking.h"
#include "Vision.h"
#include "task_fsm.h"
#if (VISION_ACTION_TEST_MODE != 0)
  #include "WS2812B.h"
#endif
#if (BT_SERIAL_ENABLED != 0)
  #include "serial.h"
#endif

#if ((TRACK_DIAG_MODE != 0) || (VISION_ACTION_TEST_MODE != 0) || (VISION_LINK_DIAG_MODE != 0) || (TRACK_I2C_DIAG_MODE != 0))
#if (TRACK_DIAG_MODE != 0)
/* 循迹传感器诊断：不用万用表，用蜂鸣器把三路原始电平"读"出来。
 * 计数规则：响 N 声 = 左*4+中*2+右；N=0 时长鸣 1 声表示 000。
 * 例：把白线压在左传感器下应响 4 声；压中为 2 声；压右为 1 声；
 *     三路都压白线响 7 声；全在黑底长鸣 1 声。据此判断 TRACK_SENSOR_INVERT 该 0 还是 1。 */
static void BuzzerDiagBeep(uint8_t n)
{
    uint8_t i;
    if (n == 0)                       /* 000：长鸣 1 声作为标识 */
    {
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(600);
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        return;
    }
    for (i = 0; i < n; i++)
    {
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(100);
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(140);
    }
}
#endif /* TRACK_DIAG_MODE */

/* 诊断串口：USART1 PA9(TX)/PA10(RX) 115200，不依赖 printf 重定向 */
static void DiagUart_Init(void)
{
    GPIO_InitTypeDef g;
    USART_InitTypeDef u;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1 | RCC_APB2Periph_AFIO, ENABLE);
    g.GPIO_Pin = GPIO_Pin_9;  g.GPIO_Mode = GPIO_Mode_AF_PP;        GPIO_Init(GPIOA, &g);  /* TX */
    g.GPIO_Pin = GPIO_Pin_10; g.GPIO_Mode = GPIO_Mode_IN_FLOATING;  GPIO_Init(GPIOA, &g);  /* RX */
    USART_StructInit(&u);
    u.USART_BaudRate = 115200;
    u.USART_WordLength = USART_WordLength_8b;
    u.USART_StopBits = USART_StopBits_1;
    u.USART_Parity = USART_Parity_No;
#if ((VISION_SCAN_ALL != 0) || (VISION_UART_ID == 1))
    /* ★视觉走 USART1(PA10) 或三路诊断：USART1 的 PA10 用于接收 ESP32 帧，
     * 必须 TX|RX 双向。否则这里会把 Vision_Init 的 RX 配置覆盖成 TX-only，
     * 导致 PA10 永远收不到帧（2026-11-26 实测定案：ESP32 帧在 USART1）。 */
    u.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
#else
    u.USART_Mode = USART_Mode_Tx;
#endif
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART1, &u);
#if ((VISION_SCAN_ALL != 0) || (VISION_UART_ID == 1))
    /* USART_Init() 会重写 CR1 并清掉 RXNEIE，必须在这里显式重开接收中断，
     * 否则 NVIC 虽使能、USART 却不会产生 RXNE 中断，PA10 仍收不到帧。 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
#endif
    USART_Cmd(USART1, ENABLE);
}
static void DiagPutc(char c)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint16_t)c);
}
static void DiagPuts(const char *s) { while (*s) DiagPutc(*s++); }
static void DiagPutNum(uint16_t v)
{
    char buf[6]; int i = 0;
    if (v == 0) { DiagPutc('0'); return; }
    while (v > 0) { buf[i++] = (char)('0' + (v % 10)); v /= 10; }
    while (i > 0) DiagPutc(buf[--i]);
}
static void DiagPutHex(uint8_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    DiagPutc('0'); DiagPutc('x');
    DiagPutc(hx[(v >> 4) & 0x0F]); DiagPutc(hx[v & 0x0F]);
}
static void DiagPutBin(uint8_t v)
{
    uint8_t i;
    for (i = 0; i < 8; i++) DiagPutc((v & (0x80 >> i)) ? '1' : '0');
}

#if (TRACK_I2C_DIAG_MODE != 0)
/* ★pyocd 内存读结果区：固定 RAM 0x20004F00，避开程序变量（ZI ~0x660）。
 * 固件本地 I2C 高速轮询 8 种读法，每种 3 字节：
 *   [0]=0xA5 魔数  [1]=循环计数
 *   读法 k (k=0..7) 占 3 字节: [2+3k]=当前值 [3+3k]=历史OR [4+3k]=历史AND
 *   k: 0=pure 1=wrrd 2=reg00 3=reg01 4=reg02 5=reg03 6=reg04 7=reg05
 *   变化位 = 历史OR & ~历史AND (曾变过的位)；读失败的轮不更新历史。
 * 用 pyocd commander: read8 0x20004F00 32 读回。 */
#define I2C_DIAG_RAM_BASE  0x20004F00
volatile uint8_t *const g_i2c_diag = (volatile uint8_t *)I2C_DIAG_RAM_BASE;
#define DIAG_NMETHOD  8

/* 蜂鸣器：用于无串口时也能读数 */
static void I2CDiagBeepN(uint8_t n)
{
    uint8_t k;
    for (k = 0; k < n; k++)
    {
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(100);
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(100);
    }
}

/* 4路循迹 I2C 多读法诊断：固件本地高速轮询 8 种读法，写 RAM。
 * 用户挡探头时，哪种读法的哪个位变化，直接看 RAM 的历史OR/AND。 */
static void TrackI2CDiagLoop(void)
{
    uint8_t v, ok, k, m;
    uint16_t loops = 0;
    uint8_t h_or[DIAG_NMETHOD];
    uint8_t h_and[DIAG_NMETHOD];
    GPIO_InitTypeDef g;

    Tick_Init();
    DiagUart_Init();
    Track_I2C_Init();

    /* 蜂鸣器 GPIO 初始化 + 静音（蜂鸣器在 GPIOB，PB1；I2C 已开 GPIOB 时钟） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BUZZER_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &g);
#if (BUZZER_ACTIVE_HIGH != 0)
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
#else
    GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
#endif

    for (k = 0; k < 32; k++) g_i2c_diag[k] = 0xEE;
    for (k = 0; k < DIAG_NMETHOD; k++) { h_or[k] = 0x00; h_and[k] = 0xFF; }
    g_i2c_diag[0] = 0xA5;
    g_i2c_diag[1] = 0;

    DiagPuts("=== 4CH TRACK I2C MULTI-READ DIAG ===\r\n");
    DiagPuts("8 methods polled locally, RAM 0x20004F00\r\n");

    for (;;)
    {
        /* k=0 pure, k=1 wrrd, k=2..7 reg00..reg05 */
        ok = Track_I2C_ReadByte(TRACK_I2C_ADDR, &v);            /* 0 pure */
        if (ok) { h_or[0] |= v; h_and[0] &= v; } else v = 0xFF;
        g_i2c_diag[2 + 0 * 3] = v;

        ok = Track_I2C_ReadAfterAddr(TRACK_I2C_ADDR, &v);       /* 1 wrrd */
        if (ok) { h_or[1] |= v; h_and[1] &= v; } else v = 0xFF;
        g_i2c_diag[2 + 1 * 3] = v;

        for (m = 0; m < 6; m++)                                  /* 2..7 reg00..05 */
        {
            k = m + 2;
            ok = Track_I2C_ReadReg(TRACK_I2C_ADDR, m, &v);
            if (ok) { h_or[k] |= v; h_and[k] &= v; } else v = 0xFF;
            g_i2c_diag[2 + k * 3] = v;
        }

        for (k = 0; k < DIAG_NMETHOD; k++)
        {
            g_i2c_diag[3 + k * 3] = h_or[k];
            g_i2c_diag[4 + k * 3] = h_and[k];
        }
        g_i2c_diag[1] = (uint8_t)(loops & 0xFF);
        loops++;
        Delay_ms(30);
    }
}
#endif /* TRACK_I2C_DIAG_MODE */

#if (TRACK_DIAG_MODE != 0)
static void TrackDiagLoop(void)
{
    GPIO_InitTypeDef g;
    uint16_t l, m, r;

    /* 蜂鸣器 GPIO */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BUZZER_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &g);
    /* ★修复：推挽输出初始化后 ODR 默认为 0（低电平）。本机蜂鸣器低电平响，
     * 若不先拉高，会在播报函数被调用前一直长鸣。此处按极性先设为静音电平。 */
#if (BUZZER_ACTIVE_HIGH != 0)
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);   /* 高电平有效：拉低静音 */
#else
    GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);     /* 低电平有效：拉高静音 */
#endif

    DiagUart_Init();
    Track_Init();                     /* 数字模式初始化 PC13/14/15（上拉输入，厂家原始接线） */

#if (TRACK_ADC_MODE != 0)
    DiagPuts("TRACK ADC DIAG - AOUT3(PA5) test\r\n");
#else
    DiagPuts("TRACK DIG DIAG\r\n");
#endif
    for (;;)
    {
        l = Track_ReadRaw(1);
        m = Track_ReadRaw(2);
        r = Track_ReadRaw(3);
        DiagPuts("L="); DiagPutNum(l);
        DiagPuts(" M="); DiagPutNum(m);
        DiagPuts(" R="); DiagPutNum(r);
        DiagPuts("\r\n");
#if (TRACK_ADC_MODE != 0)
        /* ADC 诊断：蜂鸣器固定播报右路 PA5（=已挪线的 AOUT3）的 8 档值。
         * 把右探头贴黑/贴白，响声差 2 档以上就说明 ADC 能分辨黑白。
         * 精确 0..4095 数值看串口 R=（L/M 接超声波，此时读数无意义，忽略）。 */
        BuzzerDiagBeep((uint8_t)(r / 512 + 1));   /* 0~511→1声, 512~1023→2声 ... 3584~4095→8声 */
#else
        /* 数字模式：响 N 声 = 左*4+中*2+右（原始电平，未翻转）。
         * 白线挡中路应使 M 由 1->0，此时 N 变化；000 时长鸣。 */
        BuzzerDiagBeep((uint8_t)((l ? 4 : 0) + (m ? 2 : 0) + (r ? 1 : 0)));
#endif
        Delay_ms(1000);               /* 每秒打印一次 */
    }
}
#endif /* TRACK_DIAG_MODE */
#endif /* TRACK_DIAG_MODE || VISION_ACTION_TEST_MODE */

/*
 * 竞赛小车主程序（小学组）
 * 初始化 -> 自检 -> 主循环（视觉事件 + 三路循迹 + 动作状态机 + 超时保护）
 * 主循环内禁止任何长延时阻塞。
 */
/* 蜂鸣器裸机判定循环：只初始化 GPIOB + SysTick 延时，持续"嘀—停—嘀—停"。
 * 不依赖 Tick_Init / 任何传感器 / 任何状态机，用来判定硬件与烧录是否正常。 */
#if (BUZZER_TEST_MODE != 0)
static void BuzzerOnlyTest(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BUZZER_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &g);
    for (;;)
    {
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);    Delay_ms(300);
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);  Delay_ms(300);
    #else
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);  Delay_ms(300);   /* 低电平响 */
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);    Delay_ms(300);   /* 高电平静音 */
    #endif
    }
}
#endif

/* ==================================================================
 * 视觉动作测试模式（VISION_ACTION_TEST_MODE=1）
 * ------------------------------------------------------------------
 * 目的：把循迹和超声波完全排除，只验证"ESP32-CAM 识别标志 -> STM32 做动作"。
 * 行为：上电静止待机；收到一次确认的标志帧后执行对应动作，持续 2~2.5 秒，
 *       然后自动停车回待机，可反复逐张测试。USART1 115200 实时打印 ID 和动作名。
 * 注意：本模式的电机/蜂鸣器代码与 task_fsm.c 相互独立，不影响正式比赛逻辑。
 * ================================================================== */
#if (VISION_ACTION_TEST_MODE != 0)
#define VACT_STRAIGHT_MS   2500
#define VACT_TURN_MS       2200
#define VACT_HONK_MS       2500
#define VACT_SLOW_MS       2500
#define VACT_NOTE_MS       2000

static uint32_t s_vact_end = 0;         /* 动作结束时刻，0=待机 */
static uint8_t  s_vact_id = 0;          /* 当前正在执行的动作 id */
static uint32_t s_vact_beep_next = 0;
static uint8_t  s_vact_beep_left = 0;
static uint8_t  s_vact_beep_on = 0;

static void VActBuzzer(uint8_t on)
{
#if (BUZZER_ACTIVE_HIGH != 0)
    if (on) { GPIO_SetBits(BUZZER_PORT, BUZZER_PIN); }
    else    { GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN); }
#else
    if (on) { GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN); }
    else    { GPIO_SetBits(BUZZER_PORT, BUZZER_PIN); }
#endif
}

static void VActBeepStart(uint8_t n)
{
    s_vact_beep_left = n;
    s_vact_beep_on = 0;
    s_vact_beep_next = millis();
}

/* 非阻塞鸣笛，主循环每轮调用 */
static void VActBeepUpdate(uint32_t now)
{
    if (s_vact_beep_left == 0) { return; }
    if (now < s_vact_beep_next) { return; }
    if (s_vact_beep_on)
    {
        VActBuzzer(0);
        s_vact_beep_on = 0;
        s_vact_beep_left--;
        s_vact_beep_next = now + BEEP_OFF_MS;
    }
    else
    {
        VActBuzzer(1);
        s_vact_beep_on = 1;
        s_vact_beep_next = now + BEEP_ON_MS;
    }
}

static void VActLed(uint8_t mode)
{
    switch (mode)
    {
        case 1: on_the_headlights(); break;   /* 直行：车身大灯 */
        case 2: Left_arrow(); break;          /* 左转：左箭头 */
        case 3: Right_arrow(); break;         /* 右转：右箭头 */
        default: OFF_RGB(); break;
    }
}

/* speed: -100..100，正=前进；与 task_fsm.c 的 Motor_OneSide 同逻辑 */
static void VActMotorOne(int16_t speed, uint8_t is_left)
{
    uint8_t pwm;
    uint8_t forward;

    if (speed > 100) { speed = 100; }
    if (speed < -100) { speed = -100; }
    pwm = (uint8_t)(speed < 0 ? -speed : speed);
    forward = (speed >= 0) ? 1 : 0;
#if (MOTOR_DIRECTION_INVERT != 0)
    forward = !forward;
#endif

    if (is_left)
    {
        PWM_Motor_L(pwm);
        if (speed == 0)
        {
            GPIO_ResetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
            GPIO_ResetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
        }
        else if (forward)
        {
            GPIO_SetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
            GPIO_ResetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
        }
        else
        {
            GPIO_ResetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
            GPIO_SetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
        }
    }
    else
    {
        PWM_Motor_R(pwm);
        if (speed == 0)
        {
            GPIO_ResetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
            GPIO_ResetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        }
        else if (forward)
        {
            GPIO_ResetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
            GPIO_SetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        }
        else
        {
            GPIO_SetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
            GPIO_ResetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        }
    }
}

static void VActMotor(int16_t left, int16_t right)
{
    VActMotorOne(left, 1);
    VActMotorOne(right, 0);
}

static void VActStop(void)
{
    VActMotor(0, 0);
    Servo_Move((float)SERVO_STEER_CENTER);
    VActLed(0);
    VActBuzzer(0);
}

static void VisionActionTestLoop(void)
{
    GPIO_InitTypeDef g;
    uint8_t id;
    uint32_t now;
    const char *name;

    Tick_Init();                 /* TIM1 1ms 时基，millis() 必须最先初始化 */
    Servo_Init();                /* TIM3：PA6 前轮 / PA7 云台 */
    PWM_Motor_Init();            /* TIM4：PB7 左 / PB6 右 */
    RGB_Init();                  /* WS2812B 车身灯 */
    Vision_Init();               /* USART2 接收 ESP32-CAM 帧 */
    DiagUart_Init();             /* USART1 PA9/PA10 115200 打印识别结果 */

    /* 蜂鸣器：低电平有效，初始化后必须先拉高静音 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BUZZER_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &g);
    VActBuzzer(0);

    Servo_Move((float)SERVO_STEER_CENTER);
    Servo_Distance((float)SERVO_CAM_CENTER);
    VActStop();
    VActBeepStart(1);            /* 上电短鸣 1 声，说明固件已跑起来 */

    DiagPuts("VISION ACTION TEST READY\r\n");
    DiagPuts("SIGN 1=STOP 2=STRAIGHT 3=LEFT 4=RIGHT 5=CROSSWALK ");
    DiagPuts("6=CHILDREN 7=NO_RIGHT 8=NO_LEFT\r\n");

    for (;;)
    {
        now = millis();
        Vision_Process();             /* 多帧确认 + 边沿触发 + 冷却 */
        VActBeepUpdate(now);          /* 非阻塞鸣笛 */

        if (Vision_PollEvent(&id) != 0)
        {
            /* 同一标志在动作期间重复触发则忽略，让当前动作跑完 */
            if (!((s_vact_end != 0) && (id == s_vact_id)))
            {
                s_vact_id = id;

                switch (id)
                {
                    case SIGN_STOP:                       /* 1 停止：立即停车 */
                        name = "STOP";
                        VActStop();
                        s_vact_end = now + 800;
                        break;

                    case SIGN_STRAIGHT:                   /* 2 直行：大灯 + 前进 */
                        name = "STRAIGHT";
                        Servo_Move((float)SERVO_STEER_CENTER);
                        VActMotor((int16_t)CRUISE_SPEED, (int16_t)CRUISE_SPEED);
                        VActLed(1);
                        s_vact_end = now + VACT_STRAIGHT_MS;
                        break;

                    case SIGN_LEFT:                       /* 3 左转：打左舵 + 左轮慢右轮快 */
                        name = "LEFT";
                        Servo_Move((float)SERVO_STEER_LEFT);
                        VActMotor((int16_t)TURN_INNER_SPEED, (int16_t)TURN_OUTER_SPEED);
                        VActLed(2);
                        s_vact_end = now + VACT_TURN_MS;
                        break;

                    case SIGN_RIGHT:                      /* 4 右转：打右舵 + 右轮慢左轮快 */
                        name = "RIGHT";
                        Servo_Move((float)SERVO_STEER_RIGHT);
                        VActMotor((int16_t)TURN_OUTER_SPEED, (int16_t)TURN_INNER_SPEED);
                        VActLed(3);
                        s_vact_end = now + VACT_TURN_MS;
                        break;

                    case SIGN_CROSSWALK:                  /* 5 人行横道：鸣笛 3 声 + 前进 */
                        name = "CROSSWALK";
                        Servo_Move((float)SERVO_STEER_CENTER);
                        VActMotor((int16_t)CRUISE_SPEED, (int16_t)CRUISE_SPEED);
                        VActLed(0);
                        VActBeepStart(BEEP_TIMES);
                        s_vact_end = now + VACT_HONK_MS;
                        break;

                    case SIGN_CHILDREN:                   /* 6 注意儿童：明显减速 */
                        name = "CHILDREN";
                        Servo_Move((float)SERVO_STEER_CENTER);
                        VActMotor((int16_t)SLOW_SPEED, (int16_t)SLOW_SPEED);
                        VActLed(0);
                        s_vact_end = now + VACT_SLOW_MS;
                        break;

                    case SIGN_NO_RIGHT:                   /* 7 禁止右转：不转，低速直行 + 提示音 */
                    case SIGN_NO_LEFT:                    /* 8 禁止左转 */
                        name = (id == SIGN_NO_RIGHT) ? "NO_RIGHT" : "NO_LEFT";
                        Servo_Move((float)SERVO_STEER_CENTER);
                        VActMotor((int16_t)SLOW_SPEED, (int16_t)SLOW_SPEED);
                        VActLed(0);
                        VActBeepStart(1);
                        s_vact_end = now + VACT_NOTE_MS;
                        break;

                    default:
                        name = "UNKNOWN";
                        VActStop();
                        s_vact_end = now + 500;
                        break;
                }

                DiagPuts("SIGN="); DiagPutNum(id);
                DiagPuts(" "); DiagPuts(name); DiagPuts("\r\n");
            }
        }

        if ((s_vact_end != 0) && (now >= s_vact_end))
        {
            s_vact_end = 0;
            s_vact_id = 0;
            VActStop();
            DiagPuts("-> IDLE\r\n");
        }
    }
}
#endif /* VISION_ACTION_TEST_MODE */

/* ==================================================================
 * 视觉链路诊断模式（VISION_LINK_DIAG_MODE=1）
 * ------------------------------------------------------------------
 * 上电后每 2 秒用蜂鸣器播报一次链路状态，定位"识别没反应"卡在哪一环：
 *   长鸣 1 次  = 2 秒内一帧都没收到 -> ESP32 没供电 / TX-RX 接错 / 波特率不符
 *   短鸣 1 次  = 收到帧但 id 全是 0 -> 摄像头没识别到标志（牌距/角度/光照）
 *   短鸣 3 次  = 收到 id 1..8 的帧 -> 链路+识别都通，问题在 STM32 动作侧
 * USART1(PA9/PA10) 115200 同步打印每帧 id/conf 与 2 秒统计。
 * ================================================================== */
#if (VISION_LINK_DIAG_MODE != 0)
static void VDiagBuzzer(uint8_t on)
{
#if (BUZZER_ACTIVE_HIGH != 0)
    if (on) { GPIO_SetBits(BUZZER_PORT, BUZZER_PIN); }
    else    { GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN); }
#else
    if (on) { GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN); }
    else    { GPIO_SetBits(BUZZER_PORT, BUZZER_PIN); }
#endif
}

static void VDiagBeeps(uint8_t n)
{
    uint8_t i;
    for (i = 0; i < n; i++)
    {
        VDiagBuzzer(1); Delay_ms(100);
        VDiagBuzzer(0); Delay_ms(140);
    }
}

static void VisionLinkDiagLoop(void)
{
    GPIO_InitTypeDef g;
    uint32_t period_start;
    uint32_t b1, b2, b3, f1, f2, f3;
    uint8_t  id = 0;
    uint8_t  conf = 0;

    Tick_Init();
    Vision_Init();
    DiagUart_Init();

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BUZZER_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &g);
    VDiagBuzzer(0);

    DiagPuts("VISION LINK DIAG (3 UART SCAN)\r\n");
    DiagPuts("beep LONG=no bytes, 1=USART1(PA10), 2=USART2(PA3), 3=USART3(PB11)\r\n");
    VDiagBeeps(1);
    period_start = millis();

    for (;;)
    {
        if ((millis() - period_start) >= 2000)
        {
            period_start = millis();

            b1 = Vision_GetPortBytes(1); b2 = Vision_GetPortBytes(2); b3 = Vision_GetPortBytes(3);
            f1 = Vision_GetPortFrames(1); f2 = Vision_GetPortFrames(2); f3 = Vision_GetPortFrames(3);

            DiagPuts("2s bytes U1="); DiagPutNum((uint16_t)b1);
            DiagPuts(" U2="); DiagPutNum((uint16_t)b2);
            DiagPuts(" U3="); DiagPutNum((uint16_t)b3);
            DiagPuts(" | frames U1="); DiagPutNum((uint16_t)f1);
            DiagPuts(" U2="); DiagPutNum((uint16_t)f2);
            DiagPuts(" U3="); DiagPutNum((uint16_t)f3); DiagPuts("\r\n");
            id = Vision_GetRawId(); conf = Vision_GetRawConfidence();
            DiagPuts("  last id="); DiagPutNum(id);
            DiagPuts(" conf="); DiagPutNum(conf); DiagPuts("\r\n");

            if ((b1 == 0) && (b2 == 0) && (b3 == 0))
            {
                /* 三路一个字节都没有 -> ESP32 没在发（供电/摄像头/程序） */
                DiagPuts("NO BYTES on any UART -> ESP32 not sending\r\n");
                VDiagBuzzer(1); Delay_ms(600); VDiagBuzzer(0);   /* 长鸣 1 次 */
            }
            else if (f1 > 0)
            {
                DiagPuts("FRAMES ON USART1(PA10) -> set VISION_UART_ID=1\r\n");
                VDiagBeeps(1);
            }
            else if (f2 > 0)
            {
                DiagPuts("FRAMES ON USART2(PA3) -> set VISION_UART_ID=2\r\n");
                VDiagBeeps(2);
            }
            else if (f3 > 0)
            {
                DiagPuts("FRAMES ON USART3(PB11) -> set VISION_UART_ID=3\r\n");
                VDiagBeeps(3);
            }
            else
            {
                /* 有字节但没完整帧 -> 收到了数据但帧头/校验对不上，多半波特率不对 */
                DiagPuts("BYTES BUT NO FRAME -> baud mismatch?\r\n");
                VDiagBeeps(5);
            }
        }
    }
}
#endif /* VISION_LINK_DIAG_MODE */

#if (ACTUATOR_TEST_MODE != 0)
/* 全执行器逐项测试：每项动作前先响对应声数报号，架空车体目测。
 * 顺序与声音：1=左轮正转 2=左轮反转 3=右轮正转 4=右轮反转
 *             5=前轮舵机左打 6=前轮舵机右打 7=云台左打 8=云台右打
 * 然后全程循环。蜂鸣器低电平响（BUZZER_ACTIVE_HIGH=0）。 */
static void ActuatorBeep(uint8_t n)
{
    uint8_t i;
    for (i = 0; i < n; i++)
    {
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(120);
    #if (BUZZER_ACTIVE_HIGH != 0)
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
    #else
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    #endif
        Delay_ms(130);
    }
}

/* dir: +1=正转(前进方向)，-1=反转；is_left: 1=左轮 0=右轮 */
static void ActuatorMotor(uint8_t is_left, int8_t dir, uint16_t pwm)
{
    PWM_Motor_L(0);
    PWM_Motor_R(0);
    if (is_left)
    {
        PWM_Motor_L(pwm);
        if (dir > 0)
        {
            GPIO_SetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
            GPIO_ResetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
        }
        else
        {
            GPIO_ResetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
            GPIO_SetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
        }
    }
    else
    {
        PWM_Motor_R(pwm);
        if (dir > 0)
        {
            GPIO_ResetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
            GPIO_SetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        }
        else
        {
            GPIO_SetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
            GPIO_ResetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        }
    }
}

static void ActuatorAllStop(void)
{
    PWM_Motor_L(0);
    PWM_Motor_R(0);
    GPIO_ResetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
    GPIO_ResetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
    GPIO_ResetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
    GPIO_ResetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
    Servo_Move(SERVO_STEER_CENTER);
    Servo_Distance(SERVO_CAM_CENTER);
}

static void ActuatorTestLoop(void)
{
    /* ★必须先初始化舵机(PWM TIM3)和电机(PWM TIM4)的定时器，否则没有 PWM 输出，
     * 蜂鸣器会响但执行器全不动。本函数是死循环，main 后续的初始化永远走不到。 */
    Servo_Init();
    PWM_Motor_Init();

    /* 蜂鸣器 GPIO 初始化（低电平静音） */
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BUZZER_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &g);
#if (BUZZER_ACTIVE_HIGH != 0)
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
#else
    GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
#endif

    ActuatorAllStop();
    Delay_ms(500);                 /* 上电缓冲 */

    while (1)
    {
        /* 1 = 左轮正转 */
        ActuatorBeep(1); ActuatorMotor(1, +1, 30); Delay_ms(1500); ActuatorAllStop(); Delay_ms(500);
        /* 2 = 左轮反转 */
        ActuatorBeep(2); ActuatorMotor(1, -1, 30); Delay_ms(1500); ActuatorAllStop(); Delay_ms(500);
        /* 3 = 右轮正转 */
        ActuatorBeep(3); ActuatorMotor(0, +1, 30); Delay_ms(1500); ActuatorAllStop(); Delay_ms(500);
        /* 4 = 右轮反转 */
        ActuatorBeep(4); ActuatorMotor(0, -1, 30); Delay_ms(1500); ActuatorAllStop(); Delay_ms(500);
        /* 5 = 前轮舵机左打 */
        ActuatorBeep(5); Servo_Move(SERVO_STEER_LEFT);  Delay_ms(1500); Servo_Move(SERVO_STEER_CENTER); Delay_ms(500);
        /* 6 = 前轮舵机右打 */
        ActuatorBeep(6); Servo_Move(SERVO_STEER_RIGHT); Delay_ms(1500); Servo_Move(SERVO_STEER_CENTER); Delay_ms(500);
        /* 7 = 云台舵机左打 */
        ActuatorBeep(7); Servo_Distance(45);  Delay_ms(1500); Servo_Distance(SERVO_CAM_CENTER); Delay_ms(500);
        /* 8 = 云台舵机右打 */
        ActuatorBeep(8); Servo_Distance(145); Delay_ms(1500); Servo_Distance(SERVO_CAM_CENTER); Delay_ms(500);

        Delay_ms(1500);            /* 一轮结束，停 1.5s 再循环 */
    }
}
#endif /* ACTUATOR_TEST_MODE */

#if (WIFI_MONITOR_TELEMETRY != 0)
/* ==================== WiFi 监控遥测（USART1 TX=PA9 -> ESP32 GPIO3 RX） ====================
 * 读取 task_fsm.c 写的 TrackLog RAM 缓冲（0x20004F00），加上 FSM 状态与最近视觉 ID，
 * 每 WIFI_TELEMETRY_PERIOD_MS 发一帧 ASCII 给 ESP32-CAM，供网页实时显示。
 * ★只置 USART1 的 TE 位，绝不动 RXNEIE —— PA10 仍要靠中断收 ESP32 的识别帧。 */
#define WIFI_TELE_RAM_BASE   0x20004F00
static volatile uint8_t *const g_wifi_tele_ram = (volatile uint8_t *)WIFI_TELE_RAM_BASE;

static void WiFiTele_Init(void)
{
    /* Vision_Init() 已把 PA9 配成 AF_PP、USART1 配成 RX-only 并使能；这里只补开发送使能 */
    USART1->CR1 |= USART_CR1_TE;
}

static void WiFiTele_PutC(char c)
{
    while ((USART1->SR & USART_FLAG_TXE) == RESET) { }
    USART1->DR = (uint16_t)c;
}
static void WiFiTele_Puts(const char *s) { while (*s) WiFiTele_PutC(*s++); }
static void WiFiTele_PutNum(int16_t v)
{
    char buf[8]; int i = 0; uint16_t u;
    if (v < 0) { WiFiTele_PutC('-'); u = (uint16_t)(-v); }
    else u = (uint16_t)v;
    if (u == 0) { WiFiTele_PutC('0'); return; }
    while (u > 0) { buf[i++] = (char)('0' + (u % 10)); u /= 10; }
    while (i > 0) WiFiTele_PutC(buf[--i]);
}

static void WiFiTele_Send(uint32_t now)
{
    static uint32_t s_last = 0;
    uint8_t raw, nw, err8, servo8, l8, r8;
    const volatile uint8_t *p;

    if ((now - s_last) < WIFI_TELEMETRY_PERIOD_MS) return;
    s_last = now;

    if (g_wifi_tele_ram[0] == 0xA5)
    {
        uint8_t idx = (uint8_t)(g_wifi_tele_ram[1] % 16);   /* TRACK_LOG_N=16 */
        p = &g_wifi_tele_ram[4 + 6 * idx];
        raw = p[0]; nw = p[1]; err8 = p[2]; servo8 = p[3]; l8 = p[4]; r8 = p[5];
    }
    else
    {
        raw = 0x0F; nw = 0; err8 = 128; servo8 = 90; l8 = 128; r8 = 128;
    }

    WiFiTele_Puts("$T,");
    WiFiTele_PutNum((int16_t)raw);
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)nw);
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)err8 - 128);
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)servo8);
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)l8 - 128);
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)r8 - 128);
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)TaskFSM_GetState());
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)Vision_GetRawId());
    WiFiTele_PutC(','); WiFiTele_PutNum((int16_t)Vision_GetRawConfidence());
    WiFiTele_Puts("*\r\n");
}
#endif /* WIFI_MONITOR_TELEMETRY */

int main(void)
{
#if (MOTOR_SELFTEST_MODE == 0)
    uint8_t sign_id;    /* 测试模式下不会用到，保留声明以兼容正式版主循环 */
#endif

#if (ACTUATOR_TEST_MODE != 0)
    ActuatorTestLoop();          /* 全执行器逐项测试：优先级最高，不进正常流程 */
#endif

#if (BUZZER_TEST_MODE != 0)
    BuzzerOnlyTest();            /* 裸蜂鸣判定：上电即持续响，不进正常流程 */
#endif

#if (TRACK_I2C_DIAG_MODE != 0)
    TrackI2CDiagLoop();          /* 4路循迹 I2C 扫描诊断：优先级最高，确认地址与协议 */
#endif

#if (TRACK_DIAG_MODE != 0)
    TrackDiagLoop();             /* 诊断模式：蜂鸣器播报三路电平，不进正常流程 */
#endif

#if (VISION_LINK_DIAG_MODE != 0)
    VisionLinkDiagLoop();        /* 链路诊断：蜂鸣器播报"有没有收到 ESP32 帧"，优先级最高 */
#endif

#if (VISION_ACTION_TEST_MODE != 0)
    VisionActionTestLoop();      /* 视觉动作测试：不跑循迹/防撞，识别后做动作再待机 */
#endif

    Tick_Init();                 /* TIM1 1 ms 时基，millis() */
    Servo_Init();                /* TIM3：PA6 前轮 / PA7 云台 */
    PWM_Motor_Init();            /* TIM4：PB7 左 / PB6 右 */
    Track_Init();                /* PC13/14/15 三路光电，上拉输入 */
    Vision_Init();               /* ESP32-CAM 串口帧接收（115200 8N1） */
#if (WIFI_MONITOR_TELEMETRY != 0)
    WiFiTele_Init();             /* 补开 USART1 TX，PA9 发遥测给 ESP32 GPIO3 */
#endif
#if (BT_SERIAL_ENABLED != 0)
    Serial_Init();               /* 仅在视觉不占用 USART1 且蓝牙调试打开时初始化 */
#endif

    TaskFSM_Init();              /* 蜂鸣器自检 / 舵机回中 / 灯灭 / 电机停止 */

#if (MOTOR_SELFTEST_MODE != 0)
    /* 电机方向自检：把车架空，观察左右轮是否都向前转。
     * 若某一轮反向，只改 config.h 的 MOTOR_DIRECTION_INVERT，不改主逻辑。 */
    PWM_Motor_L(30);
    PWM_Motor_R(0);
    GPIO_SetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
    GPIO_ResetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
    Delay_ms(1000);
    PWM_Motor_L(0);
    Delay_ms(500);
    PWM_Motor_R(30);
    GPIO_ResetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
    GPIO_SetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
    Delay_ms(1000);
    PWM_Motor_R(0);
    while (1) { }
#else

    while (1)
    {
        Vision_Process();                       /* 多帧确认 + 边沿触发 + 冷却 */
        if (Vision_PollEvent(&sign_id) != 0)
        {
            TaskFSM_OnSign(sign_id);            /* 实时识别、实时响应，不写死顺序 */
        }
        TaskFSM_Update();                       /* 循迹 + 动作 + 保护，全部非阻塞 */

#if (WIFI_MONITOR_TELEMETRY != 0)
        WiFiTele_Send(millis());                /* 周期发遥测帧给 ESP32，供网页监控 */
#endif

#if (BT_SERIAL_ENABLED != 0) && (ENABLE_BLUETOOTH_RX_DEBUG != 0)
        /* 只回显调试，绝不接到运动控制 */
        if (Serial_GetRxFlag() != 0)
        {
            Serial_SendByte(Serial_GetRxData());
        }
#endif
    }
#endif /* MOTOR_SELFTEST_MODE */
}
