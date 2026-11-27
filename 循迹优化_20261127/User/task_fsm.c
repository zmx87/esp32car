#include "stm32f10x.h"
#include "config.h"
#include "tick.h"
#include "task_fsm.h"
#include "PWM_Motor.h"
#include "Servo.h"
#include "Tracking.h"
#include "WS2812B.h"
#include "Vision.h"
#include "HCSR04.h"

/*
 * 动作状态机
 * 事件来自 Vision_Process()；循迹始终由 PC13/14/15 三路光电完成。
 * 所有等待用 millis() 非阻塞计时，不在循环里调用 Delay_ms()。
 */

typedef enum
{
    FSM_SELFTEST = 0,
    FSM_RUN_LINE,
    FSM_STRAIGHT,
    FSM_LEFT,
    FSM_RIGHT,
    FSM_CROSSWALK,
    FSM_CHILDREN,
    FSM_STOP,
    FSM_SEARCH,
    FSM_FINISHED
} FsmState;

typedef enum
{
    TURN_WAIT_JUNCTION = 0,
    TURN_EXECUTING,
    TURN_CENTER_STABLE
} TurnPhase;

static FsmState  s_state = FSM_SELFTEST;
static TurnPhase s_turn_phase = TURN_WAIT_JUNCTION;
static uint8_t   s_finished = 0;
static uint8_t   s_led_mode = 0xFF;          /* 0=灭 1=直行灯 2=左箭头 3=右箭头 */
static uint8_t   s_beep_left = 0;
static uint8_t   s_beep_on = 0;
static uint32_t  s_beep_next = 0;

static uint32_t  s_state_start = 0;
static uint32_t  s_run_start = 0;
static uint32_t  s_lost_start = 0;
static uint32_t  s_allon_start = 0;           /* 三路全亮(疑似冲出到绿场地)持续计时 */
static uint32_t  s_junction_start = 0;
static uint32_t  s_center_start = 0;
static uint32_t  s_search_start = 0;
static uint32_t  s_no_turn_start = 0;
static uint32_t  s_turn_wait_start = 0;
static uint8_t   s_no_turn_dir = 0;          /* 0=无，3=禁止左，4=禁止右 */
/* ★丢线找线：记住丢线前最后一次的转向方向（error 符号），全黑时沿用该方向低速找线。
 * 0=直行，>0=白线偏右(右转)，<0=白线偏左(左转)。在有效循迹帧更新。 */
static int       s_last_error_dir = 0;

/* 超声波防撞（非阻塞安全覆盖层）：
 * 状态机照常跑，只是在"防撞激活"时把电机指令钳为 0；不改 FSM 状态、不吞视觉事件。
 * 障碍消失且距离恢复到释放阈值后自动放行，继续原来的动作。 */
static uint32_t  s_us_next_ms = 0;           /* 下次触发测距的时间 */
static uint8_t   s_us_near_cnt = 0;          /* 连续"过近"次数 */
static uint8_t   s_obstacle_active = 0;      /* 1=当前防撞停车中 */
static uint16_t  s_us_cm = 999;              /* 最近一次距离(cm)，初值视为无障碍 */
static uint32_t  s_obstacle_start = 0;       /* 本次连续停车起始时刻 */
static uint32_t  s_us_cooldown_until = 0;    /* 强制放行后的屏蔽截止时间 */

/* 非阻塞轮询超声波；返回 1 表示本 cycle 应停车避碰。 */
static uint8_t Obstacle_Update(uint32_t now)
{
#if (OBSTACLE_AVOID_ENABLE != 0)
    /* 空闲且到采样周期 -> 触发一次测距（触发内部仅 15us 阻塞） */
    if (!HCSR04_IsMeasuring() && ((now - s_us_next_ms) >= OBSTACLE_SAMPLE_PERIOD_MS))
    {
        HCSR04_Trigger();
        s_us_next_ms = now;
    }

    /* 取走一次性结果（若有） */
    if (HCSR04_IsReady() != 0)
    {
        s_us_cm = HCSR04_GetValue();
    }

    /* 冷却期内忽略避障：防止贴地/支架误反射导致永久停车跑不完全程 */
    if (now < s_us_cooldown_until)
    {
        s_obstacle_active = 0;
        s_us_near_cnt = 0;
        return 0;
    }

    /* 只有"有效回波且距离过近"才计入；cm=0 表示无回波/超量程，不当障碍 */
    if ((s_us_cm > 0) && (s_us_cm < OBSTACLE_STOP_CM))
    {
        if (s_us_near_cnt < 250) { s_us_near_cnt++; }
    }
    else if (s_us_cm >= OBSTACLE_RELEASE_CM)
    {
        s_us_near_cnt = 0;
    }
    /* 介于 STOP 与 RELEASE 之间：保持计数（磁滞，防临界抖动反复启停） */

    if (s_us_near_cnt >= OBSTACLE_CONFIRM_CNT)
    {
        if (!s_obstacle_active)
        {
            s_obstacle_start = now;
        }
        s_obstacle_active = 1;
        /* 看门狗：连续停车超时 -> 强制放行一段时间，避免卡死全程 */
        if ((now - s_obstacle_start) >= OBSTACLE_MAX_STOP_MS)
        {
            s_us_cooldown_until = now + OBSTACLE_COOLDOWN_MS;
            s_obstacle_active = 0;
            s_us_near_cnt = 0;
        }
    }
    else if (s_us_near_cnt == 0)
    {
        s_obstacle_active = 0;
    }
    return s_obstacle_active;
#else
    (void)now;
    return 0;
#endif
}

#define LED_OFF()          do { LED_Set(0); } while (0)
#define LED_HEAD()         do { LED_Set(1); } while (0)
#define LED_LEFT()         do { LED_Set(2); } while (0)
#define LED_RIGHT()        do { LED_Set(3); } while (0)

#if (BUZZER_ACTIVE_HIGH != 0)
  #define Buzzer_On()      GPIO_SetBits(BUZZER_PORT, BUZZER_PIN)
  #define Buzzer_Off()     GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN)
#else
  #define Buzzer_On()      GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN)
  #define Buzzer_Off()     GPIO_SetBits(BUZZER_PORT, BUZZER_PIN)
#endif

static void Buzzer_Init_Competition(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = BUZZER_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_PORT, &GPIO_InitStructure);
    Buzzer_Off();
}

static void LED_Set(uint8_t mode)
{
    if (mode == s_led_mode)
    {
        return;
    }
    s_led_mode = mode;
    switch (mode)
    {
        case 1: on_the_headlights(); break;
        case 2: Left_arrow(); break;
        case 3: Right_arrow(); break;
        default: OFF_RGB(); break;
    }
}

static void Beep_Start(uint8_t times)
{
    s_beep_left = times;
    s_beep_on = 0;
    s_beep_next = millis();
}

/* 返回 1 表示鸣笛序列尚未结束 */
static uint8_t Beep_Update(void)
{
    uint32_t now = millis();
    if (s_beep_left == 0)
    {
        return 0;
    }
    if (now >= s_beep_next)
    {
        if (s_beep_on)
        {
            Buzzer_Off();
            s_beep_on = 0;
            s_beep_left--;
            s_beep_next = now + BEEP_OFF_MS;
        }
        else
        {
            Buzzer_On();
            s_beep_on = 1;
            s_beep_next = now + BEEP_ON_MS;
        }
    }
    return 1;
}

static void Motor_Stop(void)
{
    PWM_Motor_L(0);
    PWM_Motor_R(0);
    GPIO_ResetBits(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
    GPIO_ResetBits(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
    GPIO_ResetBits(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
    GPIO_ResetBits(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
}

/* speed: -100..100，正=前进，负=后退 */
static void Motor_OneSide(int16_t speed, uint8_t is_left)
{
    uint8_t forward;
    uint8_t pwm;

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

static void Motor_Drive(int16_t left, int16_t right)
{
    Motor_OneSide(left, 1);
    Motor_OneSide(right, 0);
}

/* 4 路循迹加权纠偏（2026-11-27 重写，解决"直行偏左导致丢线"）。
 *
 * ★为什么要重写：旧版把中间两路 b1&b2 合并成一路"中"——当白线只压在
 *   b1 或 b2 其中一格时，合并结果仍报"中路压线"→直行，分不清偏左偏右，
 *   纠偏滞后，车越跑越偏直至丢线。现在 4 格各自独立贡献偏差：
 *
 *   raw 位(Track_GetRaw4)：bit0=最左..bit3=最右；1=黑底、0=压白线。
 *   位置权重：bit0=-3 bit1=-1 bit2=+1 bit3=+3。
 *   error = Σ(压白格权重)/压白格数，范围 -3..+3：
 *     error<0 白线偏左 -> 左转；error>0 白线偏右 -> 右转；≈0 直行。
 *
 * 返回值：1 = 4 路全压白线（路口横向白线），供转向任务判断；否则 0。
 */
/* ===== 循迹实时诊断缓冲（2026-11-27）：只记录、不干预循迹行为 =====
 * RAM 0x20004F00 环形记录最近 16 次 Apply_Tracking 的输入与输出，用 ST-Link 非侵入读取。
 *   [0]=0xA5  [1]=写指针(0..15)  [2]=累计次数  [3]=FSM状态
 *   [4+6*i .. +5] = 第i帧: raw, nwhite, error+128, 舵机角, 左轮+128, 右轮+128
 * 目的：一次看清"偏左/丢线不停"到底是位序反、极性反、舵机方向反还是中值偏。 */
#define TRACK_LOG_BASE  0x20004F00
#define TRACK_LOG_N     16
static volatile uint8_t *const g_track_log = (volatile uint8_t *)TRACK_LOG_BASE;
static uint8_t s_log_wp = 0;
static uint8_t s_log_cnt = 0;

static void TrackLog(uint8_t raw, int nwhite, int error, float servo, int16_t left, int16_t right)
{
    uint8_t i = s_log_wp;
    uint8_t *p = (uint8_t *)&g_track_log[4 + 6 * i];
    g_track_log[0] = 0xA5;
    g_track_log[1] = i;
    g_track_log[2] = ++s_log_cnt;
    g_track_log[3] = (uint8_t)s_state;
    p[0] = raw;
    p[1] = (uint8_t)nwhite;
    p[2] = (uint8_t)(error + 128);
    p[3] = (uint8_t)servo;
    p[4] = (uint8_t)(left + 128);
    p[5] = (uint8_t)(right + 128);
    s_log_wp = (uint8_t)((i + 1) % TRACK_LOG_N);
}

static uint8_t Apply_Tracking(int16_t base)
{
    uint8_t raw = Track_GetRaw4();
    int w0 = (raw & 0x01) ? 0 : 1;       /* 该路压白线=1 */
    int w1 = (raw & 0x02) ? 0 : 1;
    int w2 = (raw & 0x04) ? 0 : 1;
    int w3 = (raw & 0x08) ? 0 : 1;
    int nwhite = w0 + w1 + w2 + w3;
    int error = 0;
    float servo = (float)SERVO_STEER_CENTER;
    int16_t left = base, right = base;
    uint8_t junction = 0;

    if (nwhite == 4)                      /* 4 路全压白线 = 路口 */
    {
        servo = (float)SERVO_STEER_CENTER;
        left = right = (int16_t)JUNCTION_SPEED;
        junction = 1;
    }
    else if (nwhite == 0)                 /* 全黑底 = 丢线：沿用最后转向方向低速找线，不急停 */
    {
        /* ★右拐冲出修复：右拐时白线从探头阵列右边界滑出会瞬间全黑，
         * 旧逻辑立即 left=right=0 急停，车卡死在弯里再也回不来。
         * 现改为朝丢线前的方向低速转向找线；LINE_LOST_MS 超时后仍进入
         * FSM_SEARCH 原地摆头 / SEARCH_TIMEOUT_MS 停车，安全兜底不变。 */
        if (s_last_error_dir > 0)         /* 丢线前白线偏右 -> 继续右转找线 */
        {
            servo = (float)(SERVO_STEER_CENTER - LINE_SEEK_STEER_DEG);
            left  = (int16_t)(LINE_SEEK_SPEED + LINE_SEEK_DIFF);
            right = (int16_t)(LINE_SEEK_SPEED - LINE_SEEK_DIFF);
        }
        else if (s_last_error_dir < 0)    /* 丢线前白线偏左 -> 继续左转找线 */
        {
            servo = (float)(SERVO_STEER_CENTER + LINE_SEEK_STEER_DEG);
            left  = (int16_t)(LINE_SEEK_SPEED - LINE_SEEK_DIFF);
            right = (int16_t)(LINE_SEEK_SPEED + LINE_SEEK_DIFF);
        }
        else                              /* 直行中丢线：低速直行 */
        {
            servo = (float)SERVO_STEER_CENTER;
            left = right = (int16_t)LINE_SEEK_SPEED;
        }
    }
    else
    {
        error = (w0 * -3 + w1 * -1 + w2 * 1 + w3 * 3) / nwhite;   /* -3..+3 */
#if (TRACK_ERROR_INVERT != 0)
        error = -error;              /* 位序镜像：bit0 实际在车右侧，取反修"越纠越偏" */
#endif
        error += TRACK_STRAIGHT_BIAS;
        if (error > 3)  { error = 3; }
        if (error < -3) { error = -3; }
        /* 记录最后转向方向供丢线找线沿用；error==0(直行)不覆盖，保留上次方向 */
        if (error > 0)       { s_last_error_dir = 1; }
        else if (error < 0)  { s_last_error_dir = -1; }

        /* ★边格单亮急拐（2026-11-27 视频定案，优先于温和档）：
         * 只剩4号(最右,w3)或1号(最左,w0)单亮=车头已冲到白线边缘。
         * 右弯实测：此时若按原增益(舵63°/左轮45速度24)转不到位、冲出赛道。
         * 改为降速14 + 猛拐32° + 大差速9，迅速把车头拉回白线方向。 */
        if ((nwhite == 1) && (w3 != 0))          /* 4号单亮 -> 猛右拐 */
        {
            servo = (float)(SERVO_STEER_CENTER - EDGE_SOLO_STEER_DEG);
            left  = (int16_t)(EDGE_SOLO_SPEED + EDGE_SOLO_DIFF);
            right = (int16_t)(EDGE_SOLO_SPEED - EDGE_SOLO_DIFF);
        }
        else if ((nwhite == 1) && (w0 != 0))     /* 1号单亮 -> 猛左拐 */
        {
            servo = (float)(SERVO_STEER_CENTER + EDGE_SOLO_STEER_DEG);
            left  = (int16_t)(EDGE_SOLO_SPEED - EDGE_SOLO_DIFF);
            right = (int16_t)(EDGE_SOLO_SPEED + EDGE_SOLO_DIFF);
        }
        /* ★小幅偏离温和档：仅中间两格之一单独亮(b1 或 b2)，且 1/4 号边格都没压线。
         * 白线宽 2.5cm > 中两探头间距 1.5cm，这种状态=轻微偏离，
         * 用极慢速度+小舵机角+小差速，边走边修，避免过冲/原地打转。
         * 只有1号或4号亮属大幅偏离，走上面的边格急拐分支。 */
        else if ((nwhite == 1) && ((w1 != 0) || (w2 != 0)))
        {
            servo = (float)(SERVO_STEER_CENTER - error * TRACK_SOFT_STEER_GAIN);
            left  = (int16_t)(TRACK_SOFT_SPEED + error * TRACK_SOFT_DIFF_GAIN);
            right = (int16_t)(TRACK_SOFT_SPEED - error * TRACK_SOFT_DIFF_GAIN);
        }
        else
        {
            servo = (float)(SERVO_STEER_CENTER - error * TRACK_STEER_GAIN);
            left  = (int16_t)(base + error * TRACK_DIFF_GAIN);
            right = (int16_t)(base - error * TRACK_DIFF_GAIN);
        }
    }

    Servo_Move(servo);
    Motor_Drive(left, right);
    TrackLog(raw, nwhite, error, servo, left, right);
    return junction;
}

/* 以下函数按 I2C 原始 4 路位（Track_GetRaw4）判断；1=黑底、0=压白线。
 * 本车沿白线走，"压在线上"=位 0、"离线(黑底)"=位 1。 */

/* ★方向相关路口判据（2026-11-27 20:45 按实测反馈放宽）：
 * 用户实测：识别到右转牌后车"一直靠着左边前进"，直角弯处右三路全白(raw==0x01)
 * 这个状态根本没出现，所以严格判据永远等不到路口、3秒超时放弃转向。
 * 实物直角弯是"白线向转向侧拐出去"，靠左走时右侧只有 1~2 路压白。
 * 放宽为：转向侧任一路压白 + 外侧那一路黑底，就算路口。
 *   右拐(往右拐出去)：1号(最左)黑底，且 2/3/4 任意一路压白
 *                     -> raw bit0=1 且 bit1/2/3 至少一个为0
 *   左拐(往左拐出去)：4号(最右)黑底，且 1/2/3 任意一路压白
 *                     -> raw bit3=1 且 bit0/1/2 至少一个为0
 * 兼容四路全白(raw==0x00)。仅用于 FSM_LEFT/FSM_RIGHT 的 TURN_WAIT_JUNCTION；
 * 7/8 禁止转向的路口判断保持原样。 */
static uint8_t IsTurnJunction(uint8_t is_left)
{
    uint8_t raw = Track_GetRaw4();

    if (raw == 0x00)                              /* 四路全白：兼容也算路口 */
    {
        return 1;
    }
    if (is_left)
    {
        if ((raw & 0x08) == 0) { return 0; }       /* 左拐要求4号(最右)黑底 */
        return ((raw & 0x07) != 0x07) ? 1 : 0;     /* 1/2/3 任一路压白(bit=0) */
    }
    if ((raw & 0x01) == 0) { return 0; }           /* 右拐要求1号(最左)黑底 */
    return ((raw & 0x0E) != 0x0E) ? 1 : 0;         /* 2/3/4 任一路压白(bit=0) */
}

static uint8_t Center_OnLine(void)      /* 中间两路(b1/b2)至少一路压白线 */
{
    uint8_t raw = Track_GetRaw4();
    return (((raw & 0x02) == 0) || ((raw & 0x04) == 0)) ? 1 : 0;
}

static uint8_t All_OffLine(void)        /* 4 路全黑底 = 丢线 */
{
    return (Track_GetRaw4() == 0x0F) ? 1 : 0;
}

static void Goto_State(FsmState s)
{
    s_state = s;
    s_state_start = millis();
}

static void Finish_Run(void)
{
    Motor_Stop();
    LED_OFF();
    Buzzer_Off();
    s_beep_left = 0;
    s_finished = 1;
    Goto_State(FSM_FINISHED);
}

void TaskFSM_Init(void)
{
#if (OBSTACLE_AVOID_ENABLE != 0)
    HCSR04_Init();                    /* TIM2 + PA0/PA1，防撞测距 */
#endif
    Buzzer_Init_Competition();
    RGB_Init();
    Servo_Move((float)SERVO_STEER_CENTER);
    Servo_Distance((float)SERVO_CAM_CENTER);
    Motor_Stop();
    LED_OFF();
    s_state_start = millis();
    s_run_start = s_state_start;
    s_finished = 0;
    Buzzer_On();                              /* 自检：短鸣一次 */
    s_beep_next = s_state_start + 100;
    s_beep_on = 1;
    s_beep_left = 0;
}

void TaskFSM_OnSign(uint8_t id)
{
    uint32_t now = millis();

    if (s_finished || (s_state == FSM_SELFTEST))
    {
        return;                               /* 停止后 / 自检阶段不响应任何标志 */
    }

    switch (id)
    {
        case SIGN_STOP:
            Finish_Run();                     /* 立即停车并停表 */
            break;

        case SIGN_STRAIGHT:
            LED_HEAD();
            Goto_State(FSM_STRAIGHT);
            break;

        case SIGN_LEFT:
        case SIGN_RIGHT:
            s_turn_phase = TURN_WAIT_JUNCTION;
            s_turn_wait_start = now;
            s_junction_start = 0;
            if (id == SIGN_LEFT) { LED_LEFT(); } else { LED_RIGHT(); }
#if (VISION_SIGN_BEEP_DIAG != 0)
            /* 识别确认音：右转2声、左转1声，实测时一听就知道视觉有没有识别出来 */
            Beep_Start((id == SIGN_RIGHT) ? 2 : 1);
#endif
            Goto_State((id == SIGN_LEFT) ? FSM_LEFT : FSM_RIGHT);
            break;

        case SIGN_CROSSWALK:
            Beep_Start(BEEP_TIMES);           /* 嘀-嘀-嘀，同时继续循迹 */
            Goto_State(FSM_CROSSWALK);
            break;

        case SIGN_CHILDREN:
            LED_OFF();
            Goto_State(FSM_CHILDREN);
            break;

        case SIGN_NO_RIGHT:
        case SIGN_NO_LEFT:
            s_no_turn_dir = id;               /* 7=禁止右，8=禁止左 */
            s_no_turn_start = now;
            LED_OFF();
            Goto_State(FSM_RUN_LINE);
            break;

        default:
            break;
    }
}

uint8_t TaskFSM_IsFinished(void)
{
    return s_finished;
}

uint8_t TaskFSM_GetState(void)
{
    return (uint8_t)s_state;
}

void TaskFSM_Update(void)
{
    uint32_t now = millis();

#if (TRACK_I2C_MODE != 0)
    Track_Refresh();                      /* 每帧读一次 I2C 4 路状态到缓存，本帧所有 Get_State 共用 */
#endif

    if ((s_state != FSM_FINISHED) && ((now - s_run_start) >= RUN_TIMEOUT_MS))
    {
        Finish_Run();                         /* 3 分钟超时强制停车 */
        return;
    }

    /* 自检阶段：100 ms 后关蜂鸣器，500 ms 后进入循迹 */
    if (s_state == FSM_SELFTEST)
    {
        if (s_beep_on && ((now - s_state_start) >= 100))
        {
            Buzzer_Off();
            s_beep_on = 0;
        }
        Servo_Move((float)SERVO_STEER_CENTER);
        Motor_Stop();
        LED_OFF();
        if ((now - s_state_start) >= SELFTEST_MS)
        {
            Goto_State(FSM_RUN_LINE);
        }
        return;
    }

    if (s_state == FSM_FINISHED)
    {
        Motor_Stop();
        return;
    }

    /* 蜂鸣器序列（人行横道）在所有运行状态下都要继续 */
    Beep_Update();

    /* ★超声波防撞安全覆盖层：正前方障碍过近 -> 停车且冻结状态机计时。
     * 不改 s_state、不吞视觉事件；障碍离开后自动恢复原动作。 */
    if (Obstacle_Update(now) != 0)
    {
        Motor_Stop();
        return;
    }

    /* 全线丢失保护：三路全黑底(丢线) 持续超过 LINE_LOST_MS 进入搜索 */
    if (All_OffLine())
    {
        if (s_lost_start == 0)
        {
            s_lost_start = now;
        }
        if ((s_state != FSM_SEARCH) && ((now - s_lost_start) >= LINE_LOST_MS))
        {
            s_search_start = now;
            Goto_State(FSM_SEARCH);
        }
    }
    else
    {
        s_lost_start = 0;
        if (s_state == FSM_SEARCH)
        {
            Goto_State(FSM_RUN_LINE);         /* 重新找到黑线 */
        }
    }

    /* ★冲出赛道保护：4 路全压白线(raw==0)=绿场地/浅色底伪装，持续超时 -> 搜索->停车。
     * 只在正常循迹/直行状态下生效；路口转向状态(LEFT/RIGHT)需要全白作路口特征，跳过。
     * 路口横向白线只会瞬间全白(<200ms)，ALL_ON_ESCAPE_MS 内不会误触发。 */
    if ((s_state == FSM_RUN_LINE) || (s_state == FSM_STRAIGHT))
    {
        if (Track_GetRaw4() == 0x00)
        {
            if (s_allon_start == 0) { s_allon_start = now; }
            if ((now - s_allon_start) >= ALL_ON_ESCAPE_MS)
            {
                s_search_start = now;
                s_allon_start = 0;
                Goto_State(FSM_SEARCH);
            }
        }
        else
        {
            s_allon_start = 0;
        }
    }
    else
    {
        s_allon_start = 0;
    }

    if (s_state == FSM_SEARCH)
    {
        if ((now - s_search_start) >= SEARCH_TIMEOUT_MS)
        {
            Finish_Run();                     /* 找不到线，保持停车避免出界 */
            return;
        }
        /* ★丢线后原地摆头找线：电机停住不前行，只左右打方向扫视白线。
         * 扫到线后 All_OffLine 变假 -> 自动回 FSM_RUN_LINE 继续循迹；
         * 超时仍未找到 -> Finish_Run 停车，绝不冲出赛道。 */
        if (((now - s_search_start) / SEARCH_SWEEP_MS) % 2u == 0)
        {
            Servo_Move((float)(SERVO_STEER_CENTER + SEARCH_SWEEP_DEG));
        }
        else
        {
            Servo_Move((float)(SERVO_STEER_CENTER - SEARCH_SWEEP_DEG));
        }
        Motor_Drive(0, 0);
        return;
    }

    switch (s_state)
    {
        case FSM_RUN_LINE:
        {
            uint8_t junction = Apply_Tracking((int16_t)CRUISE_SPEED);
            if (junction)
            {
                if (s_junction_start == 0) { s_junction_start = now; }

                /* 禁止转向约束在一个路口生效一次后清除 */
                if ((s_no_turn_dir != 0) && ((now - s_no_turn_start) <= NO_TURN_HOLD_MS))
                {
                    Motor_Drive((int16_t)JUNCTION_SPEED, (int16_t)JUNCTION_SPEED);
                    if ((now - s_junction_start) >= TURN_DURATION_MS)
                    {
                        s_no_turn_dir = 0;
                        s_junction_start = 0;
                    }
                }
            }
            else
            {
                s_junction_start = 0;
            }
            if ((s_no_turn_dir != 0) && ((now - s_no_turn_start) > NO_TURN_HOLD_MS))
            {
                s_no_turn_dir = 0;
            }
            break;
        }

        case FSM_STRAIGHT:
            Apply_Tracking((int16_t)CRUISE_SPEED);
            if ((now - s_state_start) >= PASS_DISTANCE_MS)
            {
                LED_OFF();
                Goto_State(FSM_RUN_LINE);
            }
            break;

        case FSM_LEFT:
        case FSM_RIGHT:
        {
            uint8_t is_left = (s_state == FSM_LEFT) ? 1 : 0;
            uint8_t junction = 0;

            if (s_turn_phase == TURN_WAIT_JUNCTION)
            {
                /* ★循迹驱动照旧；路口判据改用方向相关的三白一黑特征。
                 * Apply_Tracking 内部 nwhite==4 才返回的 junction 不再用于本阶段，
                 * 否则直角弯只出现 nwhite==3 时会被当成普通循迹而永远等不到路口。 */
                (void)Apply_Tracking((int16_t)JUNCTION_SPEED);
                junction = IsTurnJunction(is_left);
                if (junction)
                {
                    if (s_junction_start == 0) { s_junction_start = now; }
                    if ((now - s_junction_start) >= 30)
                    {
                        s_turn_phase = TURN_EXECUTING;
                        s_state_start = now;
                        s_center_start = 0;
                        s_junction_start = 0;
                    }
                }
                else
                {
                    s_junction_start = 0;
                }
                /* 等不到路口就放弃转向，宁可少转也不冲出赛道 */
                if ((s_turn_phase == TURN_WAIT_JUNCTION) &&
                    ((now - s_turn_wait_start) >= TURN_MAX_WAIT_MS))
                {
                    LED_OFF();
                    Goto_State(FSM_RUN_LINE);
                }
            }
            else if (s_turn_phase == TURN_EXECUTING)
            {
                Servo_Move((float)(is_left ? SERVO_STEER_LEFT : SERVO_STEER_RIGHT));
                Motor_Drive((int16_t)(is_left ? TURN_INNER_SPEED : TURN_OUTER_SPEED),
                            (int16_t)(is_left ? TURN_OUTER_SPEED : TURN_INNER_SPEED));
                if ((now - s_state_start) >= TURN_DURATION_MS)
                {
                    s_turn_phase = TURN_CENTER_STABLE;
                    s_state_start = now;
                    s_center_start = 0;
                }
            }
            else
            {
                junction = Apply_Tracking((int16_t)JUNCTION_SPEED);
                (void)junction;
                if (Center_OnLine())
                {
                    if (s_center_start == 0) { s_center_start = now; }
                    if ((now - s_center_start) >= JUNCTION_STABLE_MS)
                    {
                        Servo_Move((float)SERVO_STEER_CENTER);
                        LED_OFF();
                        Goto_State(FSM_RUN_LINE);
                    }
                }
                else
                {
                    s_center_start = 0;
                }
                if ((now - s_state_start) >= 1000)   /* 兜底：避免卡死在转向状态 */
                {
                    Servo_Move((float)SERVO_STEER_CENTER);
                    LED_OFF();
                    Goto_State(FSM_RUN_LINE);
                }
            }
            break;
        }

        case FSM_CROSSWALK:
            Apply_Tracking((int16_t)CRUISE_SPEED);
            if ((s_beep_left == 0) && ((now - s_state_start) >= PASS_DISTANCE_MS))
            {
                Goto_State(FSM_RUN_LINE);
            }
            break;

        case FSM_CHILDREN:
            Apply_Tracking((int16_t)SLOW_SPEED);
            if ((now - s_state_start) >= SLOW_DURATION_MS)
            {
                Goto_State(FSM_RUN_LINE);
            }
            break;

        default:
            break;
    }
}
