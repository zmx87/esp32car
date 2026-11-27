#ifndef __CONFIG_H
#define __CONFIG_H

/*
 * 竞赛小车 STM32 固件 - 全局集中配置
 * ------------------------------------------------------------
 * 现场 2 小时调试只改本文件。所有引脚 / 串口 / 速度 / 时限 / 阈值
 * 均集中在这里，禁止散落到其它源文件。
 * 修改本文件后必须重新编译并烧录；封存后无法再改。
 */

/* ==================== 编译开关 ==================== */
/* ★4路循迹 I2C 读数诊断模式（2026-11-27）：诊断已完成并定案，正式循迹=0。
 * 实测结论：地址 0x78；状态寄存器是 reg01（reg00 恒 0xF1 无效）；
 * bit0~bit3 = 从左到右 4 个探头；黑纸挡住(蓝灯灭)=1，反光/白(蓝灯亮)=0。
 * 需要重测时改回 1，用"4路循迹reg01实时监视_双击运行.bat"。 */
#define TRACK_I2C_DIAG_MODE             0

/* ★视觉链路诊断模式（2026-11-26）：1=用蜂鸣器直接判断"ESP32 有没有把帧发给 STM32"。
 * 完全不跑循迹/动作；上电后每 2 秒用蜂鸣器播报一次：
 *   长鸣 1 次 = 2 秒内一帧都没收到 -> ESP32 没供电 / TX-RX 接线错 / 波特率不对
 *   短鸣 1 次 = 收到帧但 id 全是 0   -> ESP32 没识别到标志（牌/光照/角度问题）
 *   短鸣 3 次 = 收到 id 1..8 的帧    -> 链路和识别都通，问题在 STM32 动作侧
 * USART1(PA9/PA10) 115200 同步打印每帧 id/conf 和统计。正式比赛必须 0。
 * ★与 VISION_ACTION_TEST_MODE 互斥：本宏为 1 时优先进入本诊断。 */
#define VISION_LINK_DIAG_MODE           0


/* ★视觉动作测试模式（2026-11-26）：1=只验证"摄像头识别标志 -> 执行对应动作"。
 * 本模式完全不跑循迹、不跑超声波防撞；上电后电机静止待机，ESP32-CAM 报出
 * 标志 id 后执行约 2.5 秒对应动作（前进/左转/右转/鸣笛/减速/停车），随后
 * 自动停车回到待机，可反复逐张测试。USART1(PA9/PA10) 115200 打印
 * "SIGN=xx NAME" 与 "-> IDLE"，便于确认识别与动作是否对应。
 * ★正式比赛必须改回 0 并重新编译烧录。 */
#define VISION_ACTION_TEST_MODE         0

/* 蜂鸣器裸机判定版：1=上电后无条件"嘀—停"循环响，不读任何传感器、不用任何定时器。
 * 用来一锤定音判断"完全无声"是硬件/烧录问题还是软件问题。正常比赛必须 0。 */
#define BUZZER_TEST_MODE                0

/* 比赛默认 0：蓝牙指令绝不参与运动控制，S3 必须拨到 OFF */
#define ENABLE_BLUETOOTH_CONTROL        0
/* 蓝牙串口仅打印调试（且视觉 UART 不是 USART1 时才有意义） */
#define ENABLE_BLUETOOTH_RX_DEBUG       0

/* 电机方向自检模式：1=上电后左轮 30% 正转 1s -> 停 0.5s -> 右轮 30% 正转 1s -> 停。
 * 现场确认前进方向正确后改回 0 并重新编译烧录正式版。 */
#define MOTOR_SELFTEST_MODE             0

/* ★全执行器逐项测试模式（2026-11-27）：1=上电后蜂鸣器报步骤号，依次测试
 *   1声=左轮正转 2声=左轮反转 3声=右轮正转 4声=右轮反转
 *   5声=前轮舵机左打 6声=前轮舵机右打 7声=云台舵机左打 8声=云台舵机右打
 * 每项动作前先报号，架空车体目测对应执行器是否动作、方向是否正确。
 * 测完本宏改回 0 并烧回比赛版 hex。 */
#define ACTUATOR_TEST_MODE              0

/* ★循迹传感器诊断模式：
 * 0 = 正常运行（当前；正式比赛与视觉动作测试都必须 0）。
 * 1 = 数字诊断（已废弃，数字口分不出黑白）。
 * 2 = ADC 诊断：上电后电机不转，USART1 115200 每秒打印 L/M/R 原始 ADC 值。
 *     蜂鸣器按右路(PA5)ADC 分档播报；精确数值看"循迹ADC诊断_双击运行.bat"。
 * ★厂家 2026-11-26 电话确认：模块是模拟信号，须实测数值对应黑白。诊断完后改回 0。
 * 注意：本宏非 0 会抢先进入诊断循环，导致视觉动作测试模式无法启动。 */
#define TRACK_DIAG_MODE                 0

/* ★循迹读数方式（2026-11-27 更新）：
 * 2 = 【当前】I2C 4 路模块（Hiwonder Line Follower 4ch，PB10/PB11），走 TRACK_I2C_MODE。
 *     黑底白线地图。★实测定案：黑纸挡住=1、白线/反光=0（与旧数字模块相反）。
 *     Get_State() 按 I2C 原始位返回（1=黑、0=白），task_fsm.c 的 Apply_Tracking()
 *     已对 1/2/3 路逐路取反成"1=压白线"，极性链路完整，无需再动。
 * 1 = ADC 读取（旧 3 路模拟模块 ITR20001-3，已淘汰）
 * 0 = 数字 GPIO 读取（旧 3 路数字模块，已淘汰）
 * ★三者互斥：TRACK_I2C_MODE 非 0 时优先，忽略 TRACK_ADC_MODE。 */
#define TRACK_I2C_MODE                  2
#define TRACK_ADC_MODE                  0

/* Hiwonder 4ch I2C 参数（2026-11-27 用户逐格挡探头实测定案）：
 * ADDR：0x78 —— 实测确认（发 (0x78<<1)|rw = 0xF0/0xF1 有 ACK）。
 * REG ：0x01 —— ★关键修复：reg00 恒读 0xF1 无效；reg01 才是 4 路状态寄存器。
 *       之前正式版用 0x00 会永远读到 0xF1（全 1）→ 循迹彻底失效，现已改正。
 * 读回 1 字节，实测位定义（从左到右）：
 *   bit0=第1格(最左)  bit1=第2格  bit2=第3格  bit3=第4格(最右)
 *   黑纸挡住(蓝灯灭)=1；反光/离开(蓝灯亮)=0；全离开=0x00。 */
#define TRACK_I2C_ADDR                  0x78
#define TRACK_I2C_REG                   0x01

/* ★数字模式引脚（2026-11-25 用户已把线改回厂家原始接线）：
 * 依据 = 厂家原厂 Tracking.c（PC13/14/15 + GPIO_Mode_IPU）+ 提示词硬件表第37~39行
 *   "三路循迹 PC13/PC14/PC15，Get_State(1/2/3)，1=黑线，0=反光，上拉输入"，两者一致。
 * 左路->PC13  中路->PC14  右路->PC15，上拉数字输入。
 * ★关键：PA0/PA1 从此让还给超声波（Trig=PA0 / Echo=PA1 / TIM2），两个模块不再抢脚。 */
#define TRACK_DIG_PORT                  GPIOC
#define TRACK_DIG_RCC                   RCC_APB2Periph_GPIOC
#define TRACK_DIG_LEFT_PIN              GPIO_Pin_13
#define TRACK_DIG_MID_PIN               GPIO_Pin_14
#define TRACK_DIG_RIGHT_PIN             GPIO_Pin_15

/* ADC 引脚与通道（STM32F103C8，PA0=IN0 / PA1=IN1 / PA5=IN5，均空闲且核心板引出）。
 * ★硬件改线：三路 AOUT 从 PC13/14/15 改接到 PA0/PA1/PA5：
 *   左路AOUT1->PA0  中路AOUT2->PA1  右路AOUT3->PA5；GND 共地；VCC 必须接 3.3V
 *   （接 5V 会使 AOUT 超过 3.3V 烧坏 ADC！本模块 3.3V~5V 均可供电）。 */
#define TRACK_ADC_PORT                  GPIOA
#define TRACK_ADC_LEFT_PIN              GPIO_Pin_0
#define TRACK_ADC_MID_PIN               GPIO_Pin_1
#define TRACK_ADC_RIGHT_PIN             GPIO_Pin_5
#define TRACK_ADC_LEFT_CH               ADC_Channel_0
#define TRACK_ADC_MID_CH                ADC_Channel_1
#define TRACK_ADC_RIGHT_CH              ADC_Channel_5

/* 黑白判定阈值：ADC 值 > 此值判为"压在线上(白线)"，否则黑底。
 * 12 位 ADC：0V->0，3.3V->4095。
 * ★必须先用 TRACK_DIAG_MODE=2 测出黑白实际值再定，取两者中点。默认 1500 仅占位。 */
#define TRACK_ADC_THRESHOLD             1500

/* 白线的 ADC 值是否高于黑底：1=白线电压高，0=白线电压低。
 * ITR20001 模块常见为"白线反射强->电压高"，先设 1；诊断后按实测改。 */
#define TRACK_ADC_WHITE_HIGH            1

/* 循迹极性：识别层 Get_State() 已恢复厂家原样（1=黑线、0=白反光，不翻转）。
 * 沿白线的适配在 task_fsm.c 的 Apply_Tracking() 读取后取反处理，本宏保留兼容旧配置，
 * 当前循迹逻辑不再引用它。 */
#define TRACK_SENSOR_INVERT             1

/* 视觉 UART 使用哪一路：1=USART1(PA9/PA10)，2=USART2(PA2/PA3)，3=USART3(PB10/PB11)
 * ★★2026-11-26 三串口全监听实测定案：ESP32 的帧在 USART1(PA10) 上收到（诊断版报 1 声）。
 *    之前默认猜 USART2(PA2/PA3) 是错的——扩展板 ESP32CAM 4pin 实际走 USART1。
 *    PA9 仍可作 USART1_TX 用于诊断打印，PA10=USART1_RX 收帧，收/发可分；
 *    DiagUart_Init 在 VISION_UART_ID=1 时须配成 Tx|Rx 双向且显式重开 RXNE 中断，
 *    否则会把 PA10 的接收配置覆盖掉（见 main.c 对应注释）。
 * 历史推测（已作废）：曾因"PA9/PA10 被蓝牙占用"排除 USART1，但 S3 拨 OFF 后蓝牙断电，
 *    该限制不存在；厂家 4pin 接口实际接的就是 USART1。
 * S3 拨 OFF（蓝牙断电）、S4 拨 ON（摄像头供电）、波特率 115200。 */
#define VISION_UART_ID                  1
#define VISION_BAUD                     115200

/* ★★临时诊断：双串口同时监听（只用于查接线，确认后必须改回 0）★★
 * 1 = USART2(PA2/PA3) 与 USART3(PB10/PB11) 同时开 RX 中断，共用同一套帧解析。
 *     不用万用表就能确认 ESP32 的 TX 到底接到了哪一路：哪路收到帧，线就接在哪。
 *     注意：USART3 的 TX=P B10 与 USART2 的 TX=PA2 同时设为 AF_PP，但本代码只用 RX，
 *     TX 引脚状态不影响接收；两个 RX 脚 PA3/PB11 都开内部上拉，悬空时稳定为高，不会误触发。
 * 0 = 正常：只监听 VISION_UART_ID 指定的那一路（正式比赛必须 0）。 */
#define VISION_SCAN_BOTH                0

/* ★★★三串口全监听（临时诊断，确认后必须改回 0）★★★
 * 1 = USART1(PA10) / USART2(PA3) / USART3(PB11) 三路 RX 同时监听，
 *     分别统计每路的"字节数"和"完整帧数"，找出 ESP32 到底接在哪一路。
 *     与诊断打印共存：USART1 的 PA9 仍用于打印，PA10 用于接收，互不冲突。
 * 0 = 正常：只监听 VISION_UART_ID 指定的一路（正式比赛必须 0）。 */
#define VISION_SCAN_ALL                 0

/* ==================== 电机 / 舵机引脚（按厂家源码，不得改动） ==================== */
/* 左 PWM = PB7/TIM4_CH2；右 PWM = PB6/TIM4_CH1 */
#define MOTOR_LEFT_PWM_PORT             GPIOB
#define MOTOR_LEFT_PWM_PIN              GPIO_Pin_7
#define MOTOR_RIGHT_PWM_PORT            GPIOB
#define MOTOR_RIGHT_PWM_PIN             GPIO_Pin_6

/* 左方向 PB8 / PB9；右方向 PA4 / PB5 */
#define MOTOR_LEFT_DIR1_PORT            GPIOB
#define MOTOR_LEFT_DIR1_PIN             GPIO_Pin_8
#define MOTOR_LEFT_DIR2_PORT            GPIOB
#define MOTOR_LEFT_DIR2_PIN             GPIO_Pin_9
#define MOTOR_RIGHT_DIR1_PORT           GPIOA
#define MOTOR_RIGHT_DIR1_PIN            GPIO_Pin_4
#define MOTOR_RIGHT_DIR2_PORT           GPIOB
#define MOTOR_RIGHT_DIR2_PIN            GPIO_Pin_5

/* 方向相反时只改这里（0=按厂家源码方向，1=交换） */
#define MOTOR_DIRECTION_INVERT          0

#define SERVO_STEER_CENTER              90      /* 前轮正前 */
#define SERVO_STEER_LEFT                130     /* 前轮左转 */
#define SERVO_STEER_RIGHT               50      /* 前轮右转 */
#define SERVO_CAM_CENTER                95      /* 云台正前 */

/* ==================== 蜂鸣器 / 灯 ==================== */
/* 实测确认（2026-11-24 烧录后长鸣）：硬件为低电平响、高电平静音。
 * 依据：厂家 Buzzer_Init() 写"初始化为高电平，防止开机就响"，与实物一致；
 * 提示词 FR-5"高电平响"与实物不符。默认值据此改为 0。
 * 若自检时不响，把它改成 1 即可，主逻辑不用动。 */
#define BUZZER_ACTIVE_HIGH              0
#define BUZZER_PORT                     GPIOB
#define BUZZER_PIN                      GPIO_Pin_1

/* ==================== 视觉协议 ==================== */
#define VISION_FRAME_LEN                5
#define VISION_HEAD1                    0xAA
#define VISION_HEAD2                    0x55
#define VISION_STABLE_FRAMES            3       /* 连续 N 帧相同 id 才确认 */
#define VISION_CONF_MIN                 70      /* 置信度阈值 0..100 */
#define VISION_COOLDOWN_MS              1500    /* 同一 id 冷却时间 */
#define VISION_EVENT_QUEUE_SIZE         4

/* 标志编号（不得改动） */
#define SIGN_STOP                       1
#define SIGN_STRAIGHT                   2
#define SIGN_LEFT                       3
#define SIGN_RIGHT                      4
#define SIGN_CROSSWALK                  5
#define SIGN_CHILDREN                   6
#define SIGN_NO_RIGHT                   7
#define SIGN_NO_LEFT                    8

/* ==================== 循迹 / 速度 ==================== */
/* ★2026-11-27 循迹升级为4路独立加权（见 task_fsm.c Apply_Tracking）：
 *   不再把中间两格 b1&b2 合并成一路——那是"直行偏左/偏右纠不回来"的根因。
 *   现在 4 格各自贡献偏差，白线压哪格就往哪边纠，居中才直行。 */
#define LEFT_MOTOR_TRIM                 0
#define TRACK_CENTER_CORRECTION         0
/* 直行跑偏微调：-3..+3。车总是往左偏就给正值(补偿右转)，往右偏给负值。
 * 只在确实机械偏斜时才调，默认 0。 */
#define TRACK_STRAIGHT_BIAS             0

/* ★2026-11-27 16:20 再降一档：用户反馈"稍微偏离白线后纠偏时间仍不够"。
 * 历史上 50->30(15:30)->24(16:20)，逐级降速，增益保持不变避免引入新变量。 */
#define CRUISE_SPEED                    24      /* 巡航 PWM 0..100（原50->30->24，越慢越好纠偏） */
#define SLOW_SPEED                      12      /* 注意儿童明显减速（原20->15->12） */
#define JUNCTION_SPEED                  16      /* 路口降速通过（原30->20->16） */
#define SEARCH_SPEED                    15      /* 保留兼容；新版丢线原地摆头不前进，暂不使用 */
/* ★2026-11-27 20:45 转向两轮都给力：内侧 12 太低接近电机启动死区、几乎不转，
 * 用户实测"转弯只有一个轮子在转、滚不动"。改内侧 24 / 外侧 30，两轮都明显前转，
 * 靠前轮舵机打死完成直角弯，差速仅作辅助（6 的差异）。 */
#define TURN_INNER_SPEED                24      /* 转向内侧轮（原22->14->12->24） */
#define TURN_OUTER_SPEED                30      /* 转向外侧轮（原62->38->32->30） */
#define TURN_DIFF                       18      /* 保留兼容（路口转向差速用） */
#define TRACK_PERIOD_MS                 1       /* 循迹调度周期 1 kHz */

/* ★4 路加权纠偏增益（2026-11-27）：error -3..+3 映射到舵机角与左右轮差速。
 * 舵机 = CENTER - error*STEER_GAIN：error=-3(白线最左)->90+27=117 左转；+3->63 右转。
 * 差速 = error*DIFF_GAIN：左转时左轮减速、右轮加速。觉得转太猛就调小，纠不回来就调大。 */
#define TRACK_STEER_GAIN                9
#define TRACK_DIFF_GAIN                 7       /* 原10 -> 7：降速后差速相应减小，避免纠偏时打滑 */

/* ★★小幅偏离"极慢前进 + 温和纠偏"（2026-11-27 16:30）★★
 * 用户反馈：白线宽2.5cm、中两探头(2/3号)间距1.5cm。
 *   - 只有 2 号亮(3灭) = 小幅偏右 -> 小幅左调
 *   - 只有 3 号亮(2灭) = 小幅偏左 -> 小幅右调
 * 旧逻辑所有偏离共用一套(舵机9°/格、巡航24、差速7)，小幅偏离显得过冲。
 * 现对【仅中间两格之一单独亮】(b1 或 b2 单格)启用温和档：
 *   - 速度 SOFT_SPEED=18（★2026-11-27 修正：原10=10%占空比低于电机启动死区，
 *     实测"3号单灯停车不动、无纠偏"。18% 高于死区且低于巡航24）
 *   - 舵机 SOFT_STEER_GAIN=6（单格偏±6°，原4太小、转向轮抓地力不足看不到效果）
 *   - 差速 SOFT_DIFF_GAIN=6（左右差±6，原3只有6%差速几乎看不出纠偏）
 * 其余情形维持原增益：中两格同时亮=直行；只有1号或4号亮=大幅偏离要大幅纠偏。 */
/* ★2026-11-27 21:33 积极档：单格压线加大纠偏，更快回中线（原18/6/6） */
#define TRACK_SOFT_SPEED                16
#define TRACK_SOFT_STEER_GAIN           14
#define TRACK_SOFT_DIFF_GAIN            11

/* ★★位序镜像开关（2026-11-27 15:55 修正）★★
 * 历史：此开关曾因"I2C死锁读全白->越纠越偏"的假象被设为 1。
 * 真相：根因是换线误接SCL/SDA致模块I2C死锁(读全0)，断电复位后已恢复；
 *       "越纠越偏"与位序无关，反转是误判。
 * 推演(位序/舵机已实测确认)：白线在最左(w0=1)->error=-3, 不反转时
 *       servo=90-(-3)*9=117°>90=左转(追白线,正确)。故必须 0。
 * 0 = 原始位序(当前,正确)；1 = 反转(错误,会导致越纠越偏,勿用)。
 * 若上赛道实测方向左右反了，才改回 1 重烧。 */
#define TRACK_ERROR_INVERT              0

/* ==================== 超声波防撞（HC-SR04: Trig=PA0 / Echo=PA1 / TIM2） ==================== */
/* 依据：厂家"5-超声波避障"与"8-综合功能"的 HCSR04.c/h —— Trig PA0/Echo PA1/TIM2，
 * 100us 定时中断累加 Echo 高电平时间，距离=Time*1.7cm；提示词硬件表第40~42行一致。
 * 循迹线已改回 PC13/14/15，PA0/PA1 腾空专供本模块。
 * 竞赛只做"防撞停车"：正常循迹+识别，正前方障碍过近才临时冻结运动，不脱线、不影响识别。 */
#define OBSTACLE_AVOID_ENABLE           1       /* 1=启用防撞停车；0=完全关闭 */
#define OBSTACLE_STOP_CM                15      /* 正前方 < 此距离(cm) 判为障碍 */
#define OBSTACLE_RELEASE_CM             22      /* > 此距离才解除（磁滞，防反复启停） */
#define OBSTACLE_SAMPLE_PERIOD_MS       60      /* 测距周期(ms)，>4m 回波 23.5ms 即可 */
#define OBSTACLE_CONFIRM_CNT            2       /* 连续 N 次近才停车，抗偶发回波 */
#define OBSTACLE_MAX_STOP_MS            30000   /* 连续停车上限：障碍不消失就一直停；30s 仅作极端兜底防永久卡死 */
#define OBSTACLE_COOLDOWN_MS            2000    /* 强制放行后屏蔽避障的时间(ms) */

/* ==================== 动作时限（ms） ==================== */
#define SELFTEST_MS                     500
#define PASS_DISTANCE_MS                1000    /* 直行/鸣笛/减速后前进判定 */
#define SLOW_DURATION_MS                1200    /* 注意儿童减速 >=1s */
#define TURN_DURATION_MS                400     /* 转向持续时间 */
#define TURN_MAX_WAIT_MS                3000    /* 挂起转向后最多等多久路口 */
#define JUNCTION_STABLE_MS              300     /* 中传感器重新稳定读黑线 */
/* ★识别确认提示音（2026-11-27 20:45 调试用）：识别到左/右转牌时用蜂鸣器播报，
 * 便于实测确认"视觉有没有识别出来"。右转2声、左转1声；人行横道原本3声，不冲突。
 * 正式比赛若不需要提示音，改为 0 重新编译即可。 */
#define VISION_SIGN_BEEP_DIAG            1

/* ★WiFi 监控遥测（2026-11-27）：比赛模式下把循迹/状态/识别通过 USART1_TX(PA9)
 * 周期发给 ESP32-CAM（其 GPIO3 RX 接收），供网页实时监控。
 * 帧格式：$T,raw,nwhite,err,servo,left,right,state,signid,signconf*\n
 * 100ms 一帧，115200 8N1。与 ESP32→STM32 的识别帧 GPIO1→PA10 独立、不冲突。
 * 正式比赛若不需要监控，改 0 重编译即可完全排除，不影响任何控制逻辑。 */
#define WIFI_MONITOR_TELEMETRY          1
#define WIFI_TELEMETRY_PERIOD_MS        100

#define BEEP_ON_MS                      150
#define BEEP_OFF_MS                     100
#define BEEP_TIMES                      3
#define LINE_LOST_MS                    250     /* 4路全黑底持续此时长即停车摆头找线（原600太长，会先冲出赛道） */
/* ★丢线找线（2026-11-27 右拐冲出修复）：全黑瞬间不再急停，沿用丢线前最后的
 * 转向方向低速前进+差速，给车一小段时间把线找回来。SEARCH_TIMEOUT_MS 超时仍
 * 会停车，安全兜底不变。转向角/差速按温和档取较小值，避免找线时甩头过度。 */
#define LINE_SEEK_SPEED                 14      /* 丢线找线速度：略低于温和档18，够转又不冲 */
#define LINE_SEEK_STEER_DEG             22      /* 丢线找线打舵幅度(度)：原16偏慢->22，加快扫线 */
#define LINE_SEEK_DIFF                  7       /* 丢线找线差速：原5->7，转向更有力 */
/* ★边格单亮急拐（2026-11-27 视频定案）：只剩4号(最右)/1号(最左)单亮=车头
 * 已冲到白线边缘，此时必须降速+猛拐迅速找回，否则速度太快直接冲出赛道。
 * 右弯视频里4号单亮时按原增益转不到位(舵63°/左轮45)，来不及转就出界。 */
#define EDGE_SOLO_SPEED                 14      /* 边格单亮降速：巡航24->14 */
#define EDGE_SOLO_STEER_DEG             32      /* 边格单亮猛拐：CENTER±32(右58/左122)，接近满舵 */
#define EDGE_SOLO_DIFF                  9       /* 边格单亮大差速：左右±9，配合猛拐 */
/* ★冲出赛道保护：绿色/浅色场地对红外传感器类似白线，车冲出后三路读到111，
 * 旧逻辑当成"路口"一直直行，永不停车。111 持续超过此时长即视为冲出赛道，
 * 强制进入搜索->超时停车。路口横向白线只会瞬间111(<200ms)，不受影响。
 * 绿场地图建议 800；若误触发(路口停)就加大到 1200/1500。 */
#define ALL_ON_ESCAPE_MS                300     /* 2026-11-27 从800缩短：全白(冲出到浅色地)300ms即判逃逸，避免继续前冲 */
#define SEARCH_TIMEOUT_MS               1500    /* 原地摆头找线超时 -> 停车（避免长时间卡在赛道上） */
#define SEARCH_SWEEP_MS                 120     /* 摆头换向周期(ms) */
#define SEARCH_SWEEP_DEG                35      /* 摆头幅度(度)：左右各打 35 度扫视白线 */
#define NO_TURN_HOLD_MS                 4000    /* 禁止转向约束最长保持 */
#define RUN_TIMEOUT_MS                  180000  /* 3 分钟强制停车 */

/* ==================== 其它 ==================== */
/* 蓝牙串口是否参与编译：视觉占用 USART1 时必须为 0（避免中断向量冲突） */
#if (defined(ENABLE_BLUETOOTH_CONTROL) && (ENABLE_BLUETOOTH_CONTROL != 0)) || \
    (defined(ENABLE_BLUETOOTH_RX_DEBUG) && (ENABLE_BLUETOOTH_RX_DEBUG != 0))
  #if (VISION_UART_ID != 1)
    #define BT_SERIAL_ENABLED           1
  #else
    #define BT_SERIAL_ENABLED           0
  #endif
#else
  #define BT_SERIAL_ENABLED             0
#endif

#endif /* __CONFIG_H */
