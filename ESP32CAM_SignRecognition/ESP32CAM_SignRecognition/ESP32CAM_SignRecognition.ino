/*
 * ESP32-CAM 标志识别固件 —— 2026 浙江省创新机器人制作比赛（小学组）
 * ---------------------------------------------------------------
 * 硬件：AI-Thinker ESP32-CAM + OV2640，Arduino IDE 2.3.10 / esp32 core 2.0.17
 * 功能：采集 -> 识别 8 类标志 -> 通过 UART0(TX=GPIO1/RX=GPIO3) 发送 5 字节帧
 * 帧格式：AA 55 id conf checksum，115200 8N1，约 10 Hz
 * 约束：不用 WiFi / 蓝牙，不开板载闪光灯，不参与电机控制。
 *
 * ★烧录时必须拔掉扩展板接线（GPIO0/GPIO1/GPIO3 与下载启动有关）。
 * ★识别算法已封装为独立库 sign_recognition.h/.cpp + sign_templates.h：
 *   库内 8 类 x 32 张多维度增强模板（距离/平移/倾斜/亮度/色彩/噪声/模糊）。
 *   改善识别只改库或重跑 tools/augment_train.py，不动本文件主逻辑。
 * ★现场标定串口发 1..8，特征存入库的独立 NVS 命名空间。
 * ★编号以规则 PDF 为准：1停止 2直行 3左转 4右转 5人行 6儿童 7禁止右转 8禁止左转。
 * ★串口命令：v=看当前画面 s=看已存模板 l=列模板 p=诊断 x=强制分类 1..8=存模板 c=清空 h=帮助。
 * ★真实样本采集：w1..w8=抓当前帧 80x60 RGB565 发给 PC（供 tools/collect_real_samples.py 连拍训练）。
 */

#include "esp_camera.h"
#include "sensor.h"
#include "soc/rtc_cntl_reg.h"
#include <Preferences.h>
#include <math.h>
#include <string.h>

/* ★WiFi 监控开关（2026-11-27）：1=连 WiFi 开网页监控；0=纯比赛识别固件（原行为）。
 * 网页同时显示摄像头画面、四路循迹压线、识别图标、小车状态。
 * 正式比赛若不需要监控，改 0 重编译即可，与比赛版固件完全一致。 */
#define WIFI_MONITOR_ENABLE      1

/* ★CNN 识别开关（2026-11-27 第二方案）：1=红框检测+透视矫正+微缩CNN分类（esp32car2方案）；
 * 0=沿用原 gray-NCC 模板库。CNN 权重在 tiny_cnn_weights.h，输出 STM32 编号 1..8。 */
#define CNN_CLASSIFY_ENABLE      1
#if (WIFI_MONITOR_ENABLE != 0)
  #include "img_converters.h"     /* frame2jpg/fmt2jpg：RGB565 -> JPEG */
  #include "wifi_monitor.h"
#endif

/* ================= 集中可调参数（现场只改这里） ================= */
#define SIGN_BAUD              115200
#define FRAME_INTERVAL_MS      100      /* 发送频率约 10 Hz */
#define DETECT_W               80       /* 320x240 -> 80x60 采样网格 */
#define DETECT_H               60
#define SIG_SIZE               16       /* 16x16 归一化特征（模板匹配用） */
#define STABLE_FRAMES          5        /* ESP32 侧多帧确认（对齐 esp32car2 DEBOUNCE_FRAMES=5） */
/* ★安全机制（对齐 esp32car2 decision.py）：
 *   - 单帧置信度 <60% 不参与确认（CONF_THRESH=0.60）
 *   - 同类标志触发后冷却 3s，避免同一牌反复触发（SAME_SIGN_COOLDOWN=3.0）
 *   - 任意标志触发后 0.8s 内不再接新触发（ANY_TRIGGER_COOLDOWN=0.8） */
#define CNN_CONF_MIN           60       /* 0..100，对齐 esp32car2 CONF_THRESH=0.60 */
#define SAME_SIGN_COOLDOWN_MS  3000
#define ANY_TRIGGER_COOLDOWN_MS 800
/* 阈值按 2026-11-24 实物实测重新标定：
 *   同一标志：现场模板 71~85 分
 *   同类不同标志（蓝底四兄弟 2/3/4/5）：50~59 分
 *   官方 PDF 模板对实物：30~58 分（PDF 裁图 vs 实物打印+摄像头，差异大）
 * 故现场阈值取 62 分隔；官方模板必须大幅领先才敢采纳，否则蓝底方向必混。 */
#define MATCH_THRESHOLD        50       /* 官方默认模板采纳阈值（还须领先次高 OFFICIAL_LEAD_MIN） */
#define SAVED_MATCH_MIN        56       /* 现场模板阈值：实测同标志 59-83，降至56救拍摄偏差大的标志 */
#define SAVED_LEAD_MIN         6        /* 现场模板须领先次高 6 分，防两个相似标志都高分时乱选 */
#define OFFICIAL_LEAD_MIN      8        /* 官方模板领先次高至少 8 分，防 2/3/4 混淆 */
#define USE_TEMPLATE           1        /* 有模板时优先模板匹配 */
/* 新方法：灰度 NCC 阈值。官方图矩阵中不同标志最高相似度 0.80(2/3/4互)、0.72(7/8互)，
 * 同一标志 1.0。现场标定后同标志应 >0.85。取 0.80 并要求领先次高 0.04。 */
#define GRAY_MATCH_MIN         0.80f    /* 现场灰度模板采纳阈值 */
#define GRAY_LEAD_MIN          0.04f    /* 领先次高最小差值 */
#define GRAY_DEFAULT_MIN       0.72f    /* 官方灰度模板阈值（较低，供未标定时兜底） */
#define MIN_RED_PIXELS         55       /* 旧绝对色差红框最小红点数（残留诊断用） */
/* ★库模板训练用相对色差红框：参数必须与 tools/augment_train.py 完全一致，
 * 否则训练/推理特征空间错位（2026-11-24 实测 NCC=-0.38，库几乎失效）。 */
#define LIB_RED_MIN_PIXELS     24       /* 80x60 网格上相对红点下限 = 80*60/200 */
#define CAM_PWDN_PIN           32       /* 必须拉低才开摄像头 */
#define FLASH_LED_PIN          4        /* 比赛中禁止点亮 */
#define PRINT_DEBUG            0        /* 调试打印开关（不影响帧协议） */

/* 标志编号，必须与 STM32 config.h 一致，不得改动 */
#define SIGN_STOP              1
#define SIGN_STRAIGHT          2
#define SIGN_LEFT              3
#define SIGN_RIGHT             4
#define SIGN_CROSSWALK         5
#define SIGN_CHILDREN          6
#define SIGN_NO_RIGHT          7
#define SIGN_NO_LEFT           8
#include "default_templates.h"        /* 旧 16x16 颜色模板：仅作库无把握时的兜底 */
#include "default_gray_templates.h"   /* 旧单张灰度模板：仅用于 v/s 诊断对照 */
#include "sign_recognition.h"         /* ★标志识别库：所有识别逻辑与增强模板都在库内 */

/* AI-Thinker ESP32-CAM 摄像头引脚（厂家例程原值，勿改） */
#define PWDN_GPIO_NUM          32
#define RESET_GPIO_NUM         -1
#define XCLK_GPIO_NUM           0
#define SIOD_GPIO_NUM          26
#define SIOC_GPIO_NUM          27
#define Y9_GPIO_NUM            35
#define Y8_GPIO_NUM            34
#define Y7_GPIO_NUM            39
#define Y6_GPIO_NUM            36
#define Y5_GPIO_NUM            21
#define Y4_GPIO_NUM            19
#define Y3_GPIO_NUM            18
#define Y2_GPIO_NUM             5
#define VSYNC_GPIO_NUM         25
#define HREF_GPIO_NUM          23
#define PCLK_GPIO_NUM          22

/* ================= 内部缓冲 ================= */
static uint8_t g_gray[DETECT_W * DETECT_H];
/* 相对色差红框掩码：与训练脚本 red_bbox 完全同款（r 明显大于 g/b 即可），
 * 不依赖绝对亮度，暗光/强光下红圈都能框住。库模板就是按这个掩码生成的。 */
static uint8_t g_redRel[DETECT_W * DETECT_H];
static uint8_t g_red[DETECT_W * DETECT_H];
static uint8_t g_blue[DETECT_W * DETECT_H];
static uint8_t g_yellow[DETECT_W * DETECT_H];
static uint8_t g_white[DETECT_W * DETECT_H];
static uint8_t g_sig[SIG_SIZE * SIG_SIZE];
static uint8_t g_lastSig[SIG_SIZE * SIG_SIZE];
/* 32x32 归一化灰度特征（int8），NCC 匹配用。灰度减均值除标准差后量化，抗光照波动 */
static int8_t g_graySig[GRAY_SIZE * GRAY_SIZE];
/* 真实样本采集缓冲：80x60 RGB565（按 step4 从原图采样），w 命令时发给 PC */
static uint16_t g_capRGB[DETECT_W * DETECT_H];
/* 采集期间暂停 10Hz 二进制帧，避免 AA55 帧污染图像数据 */
static volatile bool g_holdFrames = false;
static uint8_t g_hasSig = 0;
static int g_lastBx = 0, g_lastBy = 0, g_lastBw = 80, g_lastBh = 60;

static uint8_t  g_candidate = 0;
static uint8_t  g_candidateCount = 0;
static uint8_t  g_candidateConf = 0;
/* 网页显示专用：8 帧滑动窗口投票（仅用于监控展示，不参与发 STM32 的执行判定） */
#define DISP_WINDOW   8
#define DISP_MIN_VOTE 3
static uint8_t g_dispHist[DISP_WINDOW] = {0};
static uint8_t g_dispIdx = 0;
static uint8_t g_dispSign = 0;       /* 投票后的稳定标志：0=无 */
/* 安全机制：同类标志冷却 + 任意触发全局冷却（毫秒），基于 millis() */
static uint32_t g_cooldownUntil[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static uint32_t g_anyCooldownUntil = 0;
#if (CNN_CLASSIFY_ENABLE != 0)
static uint8_t g_cnnReady = 0;   /* CNN PSRAM 缓冲是否就绪 */
#endif
static uint32_t g_lastFrameMs = 0;
static bool     g_cameraReady = false;
static Preferences prefs;

/* ================= 基础工具 ================= */
static inline uint8_t R5(uint16_t p) { return (uint8_t)((p >> 11) & 0x1F) * 8; }
static inline uint8_t G6(uint16_t p) { return (uint8_t)((p >> 5) & 0x3F) * 4; }
static inline uint8_t B5(uint16_t p) { return (uint8_t)(p & 0x1F) * 8; }

/* CNN 头文件依赖上面的 R5/G6/B5 与 DETECT_W/H，故放在此处 include */
#if (CNN_CLASSIFY_ENABLE != 0)
  #include "cnn_vision.h"
  #include "cnn_infer.h"
#endif

static bool InitCamera(void)
{
    camera_config_t config;
    esp_err_t err;

    pinMode(CAM_PWDN_PIN, OUTPUT);
    digitalWrite(CAM_PWDN_PIN, LOW);        /* 拉低 PWDN 开启摄像头 */
    pinMode(FLASH_LED_PIN, OUTPUT);
    digitalWrite(FLASH_LED_PIN, LOW);       /* 闪光灯永远关闭：功耗和反光 */

    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;        /* GPIO0：保持悬空，勿外接 */
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_RGB565; /* 免 JPEG 解码，直接读像素 */
    config.frame_size = FRAMESIZE_QVGA;     /* 320x240 */
    config.jpeg_quality = 12;
    config.fb_count = psramFound() ? 2 : 1;

    err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
#if PRINT_DEBUG
        Serial.printf("Camera init failed 0x%x\n", err);
#endif
        return false;
    }

    /* 自动曝光 + 自动增益：应对场地光照变化；阈值可用串口命令标定 */
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != NULL)
    {
        sensor->set_brightness(sensor, 0);
        sensor->set_contrast(sensor, 0);
        sensor->set_whitebal(sensor, 1);
        sensor->set_gain_ctrl(sensor, 1);
        sensor->set_exposure_ctrl(sensor, 1);
        sensor->set_aec2(sensor, 1);
    }
    return true;
}

/* 把 RGB565 原图按 4 像素步长采样到 80x60，生成灰度与颜色掩码 */
static void DownsampleFrame(camera_fb_t *fb)
{
    const int step = 4;
    for (int y = 0; y < DETECT_H; y++)
    {
        int sy = y * step;
        for (int x = 0; x < DETECT_W; x++)
        {
            int sx = x * step;
            int idx = y * DETECT_W + x;
            int src = sy * (int)fb->width + sx;
            uint16_t p;
            uint8_t r, g, b, gray;

            if (src >= (int)(fb->width * fb->height))
            {
                g_gray[idx] = 0;
                g_red[idx] = g_blue[idx] = g_yellow[idx] = g_white[idx] = 0;
                continue;
            }
            /* OV2640 输出大端 RGB565，ESP32 是小端，必须手动按大端组装，
             * 否则高低字节颠倒、红蓝互换，红框定位永远失败。 */
            {
                int off = src * 2;
                p = (uint16_t)((fb->buf[off] << 8) | fb->buf[off + 1]);
            }
            r = R5(p); g = G6(p); b = B5(p);
            gray = (uint8_t)((r * 77 + g * 150 + b * 29) >> 8);
            g_gray[idx] = gray;

            /* 阈值用规则 PDF 官方 8 张标志图逐像素校准过 */
            g_red[idx] = (r > 120 && g < 110 && b < 110 &&
                          r > g * 13 / 10 && r > b * 13 / 10) ? 1 : 0;
            /* 训练侧同款相对色差红框（r>50 且 r>g*1.12+6 且 r>b*1.12+6）。
             * 库模板用它定位红框，运行时必须一致，否则特征空间错位。 */
            g_redRel[idx] = (r > 50 && r > g * 112 / 100 + 6 &&
                             r > b * 112 / 100 + 6) ? 1 : 0;
            g_blue[idx] = (b > 90 && b > r * 12 / 10 && b > g * 11 / 10) ? 1 : 0;
            g_yellow[idx] = (r > 110 && g > 100 && b < g * 65 / 100 &&
                             r > g * 90 / 100 && r < g * 160 / 100) ? 1 : 0;
            g_white[idx] = (r > 170 && g > 170 && b > 170 &&
                            (r > g ? r - g : g - r) < 45 &&
                            (g > b ? g - b : b - g) < 45) ? 1 : 0;

#if (CNN_CLASSIFY_ENABLE != 0)
            /* CNN 透视矫正需要原始 RGB565（每帧都采样，代价小） */
            int off2 = src * 2;
            g_capRGB[idx] = (off2 + 1 < (int)(fb->len))
                            ? (uint16_t)((fb->buf[off2] << 8) | fb->buf[off2 + 1]) : 0;
#endif
        }
    }
}

/* 红色外框粗定位：返回 1 表示找到候选区域 */
static bool FindRedBox(int *bx, int *by, int *bw, int *bh)
{
    int minx = DETECT_W, miny = DETECT_H, maxx = -1, maxy = -1;
    int count = 0;
    for (int y = 0; y < DETECT_H; y++)
    {
        for (int x = 0; x < DETECT_W; x++)
        {
            /* 用相对色差掩码，与库模板训练 red_bbox 完全同款 */
            if (g_redRel[y * DETECT_W + x])
            {
                count++;
                if (x < minx) minx = x;
                if (x > maxx) maxx = x;
                if (y < miny) miny = y;
                if (y > maxy) maxy = y;
            }
        }
    }
    if (count < LIB_RED_MIN_PIXELS || maxx < 0) return false;

    int w = maxx - minx + 1;
    int h = maxy - miny + 1;
    if (w < 8 || h < 8 || w > DETECT_W - 2 || h > DETECT_H - 2) return false;
    if (count * 100 < w * h * 4) return false;   /* 红点过于分散则丢弃（训练同款 4%） */

    minx -= 1; miny -= 1;
    w += 2; h += 2;
    if (minx < 0) minx = 0;
    if (miny < 0) miny = 0;
    if (minx + w > DETECT_W) w = DETECT_W - minx;
    if (miny + h > DETECT_H) h = DETECT_H - miny;

    *bx = minx; *by = miny; *bw = w; *bh = h;
    return true;
}

/* 把候选区域归一化成 16x16 特征：高 4bit=灰度，低 4bit=颜色类别 */
static void BuildSignature(int bx, int by, int bw, int bh, uint8_t *sig)
{
    for (int sy = 0; sy < SIG_SIZE; sy++)
    {
        int y0 = by + (sy * bh) / SIG_SIZE;
        int y1 = by + ((sy + 1) * bh) / SIG_SIZE;
        if (y1 <= y0) y1 = y0 + 1;
        for (int sx = 0; sx < SIG_SIZE; sx++)
        {
            int x0 = bx + (sx * bw) / SIG_SIZE;
            int x1 = bx + ((sx + 1) * bw) / SIG_SIZE;
            if (x1 <= x0) x1 = x0 + 1;
            int sum = 0, n = 0, cr = 0, cb = 0, cy = 0, cw = 0;
            for (int yy = y0; yy < y1; yy++)
            {
                for (int xx = x0; xx < x1; xx++)
                {
                    int i = yy * DETECT_W + xx;
                    sum += g_gray[i];
                    if (g_red[i]) cr++;
                    else if (g_blue[i]) cb++;
                    else if (g_yellow[i]) cy++;
                    else if (g_white[i]) cw++;
                    n++;
                }
            }
            /* 红 > 蓝 > 黄 > 深色(黑箭头) > 白 > 深灰 */
            uint8_t cls = 0;
            int best = 0;
            if (cr > best) { best = cr; cls = 1; }
            if (cb > best) { best = cb; cls = 2; }
            if (cy > best) { best = cy; cls = 3; }
            if (best == 0)
            {
                int cdark = 0;
                for (int yy = y0; yy < y1; yy++)
                    for (int xx = x0; xx < x1; xx++)
                        if (g_gray[yy * DETECT_W + xx] < 70) cdark++;
                if (cdark >= 2) cls = 5;
                else if (cw > 0) cls = 4;
                else if (sum / (n > 0 ? n : 1) < 70) cls = 5;
            }
            uint8_t gray4 = (uint8_t)(sum / (n > 0 ? n : 1) >> 4);
            if (gray4 > 15) gray4 = 15;
            sig[sy * SIG_SIZE + sx] = (uint8_t)((gray4 << 4) | cls);
        }
    }
}

/* ============ 新方法：32x32 归一化灰度 + NCC ============
 * 对红框区域取 32x32 灰度，减均值除标准差后量化成 int8。
 * 这样光照明暗、对比度变化都被归一化掉，比固定 RGB 阈值稳得多。
 * 官方模板离线验证：亮度 0.5~1.5 倍、对比度 +50、噪声、±8°旋转下 8/8 全对。 */
/* 双线性采样单个灰度点（源为 80x60 网格，边界 clamp）。
 * ★必须与训练脚本 tools/augment_train.py 的 PIL BILINEAR 语义一致：
 *   center-aligned：src = (dst+0.5)*scale - 0.5。实测改动前用区域平均，
 *   训练/推理 NCC=-0.38 导致库几乎失效；改双线性后离线回到 ~86%。 */
static inline uint8_t GrayBilinear(float fx, float fy)
{
    int x0 = (int)floorf(fx);
    int y0 = (int)floorf(fy);
    float wx1 = fx - x0, wx0 = 1.0f - wx1;
    float wy1 = fy - y0, wy0 = 1.0f - wy1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    int x1 = x0 + 1, y1 = y0 + 1;
    if (x1 >= DETECT_W) x1 = DETECT_W - 1;
    if (y1 >= DETECT_H) y1 = DETECT_H - 1;
    float acc = (float)g_gray[y0 * DETECT_W + x0] * wx0 * wy0 +
                (float)g_gray[y0 * DETECT_W + x1] * wx1 * wy0 +
                (float)g_gray[y1 * DETECT_W + x0] * wx0 * wy1 +
                (float)g_gray[y1 * DETECT_W + x1] * wx1 * wy1;
    if (acc < 0) acc = 0;
    if (acc > 255) acc = 255;
    return (uint8_t)acc;
}

static void BuildGraySignature(int bx, int by, int bw, int bh, int8_t *out)
{
    /* 主程序只负责摄像头适配：红框双线性采样成 32x32 灰度。
     * 归一化/量化/匹配全部由识别库完成，主程序不感知算法细节。 */
    static uint8_t raw[GRAY_SIZE * GRAY_SIZE];
    for (int sy = 0; sy < GRAY_SIZE; sy++)
    {
        float fy = (float)by + (float)(sy + 0.5f) * bh / GRAY_SIZE - 0.5f;
        for (int sx = 0; sx < GRAY_SIZE; sx++)
        {
            float fx = (float)bx + (float)(sx + 0.5f) * bw / GRAY_SIZE - 0.5f;
            raw[sy * GRAY_SIZE + sx] = GrayBilinear(fx, fy);
        }
    }
    SignRec::buildFeature(raw, out);
}

/* 归一化互相关：两个都已量化，直接点积/(N*SCALE^2)，范围约 -1..1 */
static float GrayNCC(const int8_t *a, const int8_t *b)
{
    long acc = 0;
    for (int i = 0; i < GRAY_SIZE * GRAY_SIZE; i++) acc += (int)a[i] * (int)b[i];
    return (float)acc / ((float)(GRAY_SIZE * GRAY_SIZE) * GRAY_SCALE * GRAY_SCALE);
}

static uint8_t TemplateScore(const uint8_t *a, const uint8_t *b)
{
    int sameCls = 0, nearGray = 0;
    for (int i = 0; i < SIG_SIZE * SIG_SIZE; i++)
    {
        if ((a[i] & 0x0F) == (b[i] & 0x0F)) sameCls++;
        int d = (int)(a[i] >> 4) - (int)(b[i] >> 4);
        if (d < 0) d = -d;
        if (d <= 2) nearGray++;
    }
    return (uint8_t)((sameCls * 70 + nearGray * 30) / (SIG_SIZE * SIG_SIZE));
}

/* 现场标定可视化：把 16x16 特征按颜色类别打成 ASCII，肉眼确认存进去的是什么。
 * . 浅灰  # 深/黑  R 红  B 蓝  Y 黄  W 白 */
static void PrintSigASCII(const uint8_t *sig)
{
    Serial.println("----- 16x16 signature -----");
    for (int y = 0; y < SIG_SIZE; y++)
    {
        char line[SIG_SIZE + 1];
        for (int x = 0; x < SIG_SIZE; x++)
        {
            uint8_t cls = sig[y * SIG_SIZE + x] & 0x0F;
            char c = '.';
            if (cls == 5) c = '#';
            else if (cls == 1) c = 'R';
            else if (cls == 2) c = 'B';
            else if (cls == 3) c = 'Y';
            else if (cls == 4) c = 'W';
            line[x] = c;
        }
        line[SIG_SIZE] = 0;
        Serial.println(line);
    }
}

static uint16_t SigChecksum(const uint8_t *sig)
{
    uint16_t s = 0;
    for (int i = 0; i < SIG_SIZE * SIG_SIZE; i++) s = (uint16_t)(s + sig[i]);
    return s;
}

/* 与 8 个官方默认模板逐一打分，返回最像的编号与分数，并打印全部 8 个分数 */
static uint8_t MatchOfficialAll(const uint8_t *sig, uint8_t *bestScore)
{
    uint8_t bestId = 0;
    *bestScore = 0;
    Serial.print("MATCH official: ");
    for (uint8_t i = 0; i < 8; i++)
    {
        uint8_t sc = TemplateScore(sig, DEFAULT_TEMPLATE[i]);
        Serial.printf("%d=%d ", i + 1, sc);
        if (sc > *bestScore) { *bestScore = sc; bestId = i + 1; }
    }
    Serial.println();
    return bestId;
}

/* 启发式原始判据量，供 v 命令打印，便于现场精确校准方向阈值（kdx 正负等） */
static int   g_dbg_cr, g_dbg_cb, g_dbg_cyc, g_dbg_cw, g_dbg_cd;
static int   g_dbg_wl, g_dbg_wr, g_dbg_wu, g_dbg_wd;
static float g_dbg_kdx, g_dbg_kdx_bot;
static int   g_dbg_kn, g_dbg_kn_bot, g_dbg_total;

/* 颜色/形状启发式：直接用 80x60 掩码统计，阈值为官方 8 张标志图实测值。
 * 注意：禁止转向标志的箭头是黑色，方向判据是深色重心；蓝底箭头是白色，
 * 方向判据是左右/上下白色像素数量。 */
static void HeuristicClassify(int bx, int by, int bw, int bh, uint8_t *id, uint8_t *conf)
{
    int x0 = bx + bw / 5;
    int x1 = bx + (bw * 4) / 5;
    int y0 = by + bh / 5;
    int y1 = by + (bh * 4) / 5;
    int cx = (x0 + x1) / 2;
    int cy = (y0 + y1) / 2;
    if (x1 <= x0) x1 = x0 + 1;
    if (y1 <= y0) y1 = y0 + 1;

    int cr = 0, cb = 0, cyc = 0, cw = 0, cd = 0;
    int wl = 0, wr = 0, wu = 0, wd = 0;
    long kx = 0; int kn = 0;
    /* 禁转方向用下半区黑重心：官方模板里禁右箭杆在左下、禁左箭杆在右下，
     * 差 2~3 格，比整体重心(差<1格、被红斜杠稀释)鲁棒得多。 */
    long kxb = 0; int knb = 0;
    int ybot = y0 + (y1 - y0) * 60 / 100;      /* 下部 40% */

    for (int yy = y0; yy < y1; yy++)
    {
        for (int xx = x0; xx < x1; xx++)
        {
            int i = yy * DETECT_W + xx;
            if (g_red[i]) cr++;
            else if (g_blue[i]) cb++;
            else if (g_yellow[i]) cyc++;
            else if (g_white[i])
            {
                cw++;
                if (xx < cx) wl++; else wr++;
                if (yy < cy) wu++; else wd++;
            }
            else if (g_gray[i] < 70)
            {
                cd++;
                kx += xx; kn++;
                if (yy >= ybot) { kxb += xx; knb++; }
            }
        }
    }
    int total = (x1 - x0) * (y1 - y0);
    float kdx = (kn > 0) ? (float)kx / kn - cx : 0.0f;
    float kdx_bot = (knb > 2) ? (float)kxb / knb - cx : kdx;   /* 下半区黑重心，样本不足退回整体 */

    /* 保存原始判据量供 v 命令诊断 */
    g_dbg_cr = cr; g_dbg_cb = cb; g_dbg_cyc = cyc; g_dbg_cw = cw; g_dbg_cd = cd;
    g_dbg_wl = wl; g_dbg_wr = wr; g_dbg_wu = wu; g_dbg_wd = wd;
    g_dbg_kdx = kdx; g_dbg_kdx_bot = kdx_bot; g_dbg_kn = kn; g_dbg_kn_bot = knb; g_dbg_total = total;

    /* 黄色门 8%→4%：实测儿童牌框内黄像素占比约 4.8%，原门限进不去 */
    if (cyc * 100 > total * 4)                  /* 黄色三角 = 注意儿童 */
    {
        *id = SIGN_CHILDREN; *conf = 88; return;
    }

    if (cb * 100 > total * 12)                  /* 蓝底：直行 / 左 / 右 / 人行横道 */
    {
        if (wd * 10 > wu * 14)                  /* 行人三角在下半部 */
        {
            *id = SIGN_CROSSWALK; *conf = 84; return;
        }
        if (wr * 10 > wl * 12)                  /* 左转箭头主体偏右 */
        {
            *id = SIGN_LEFT; *conf = 86; return;
        }
        if (wl * 10 > wr * 11)                  /* 右转箭头主体偏左 */
        {
            *id = SIGN_RIGHT; *conf = 86; return;
        }
        *id = SIGN_STRAIGHT; *conf = 86; return;
    }

    /* 红底门从 15% 降到 2%：禁转标志是白底+红圈+黑斜杠，框内红色占比极低
     * （实测禁右 cr=11/378=2.9%、禁左 cr=31/420=7.4%），原门限根本进不来。
     * 同时要求黑色像素较多以排除蓝底白箭头标志误入。 */
    if (cr * 100 > total * 2 && cd * 100 > total * 8)   /* 红圈 + 黑箭头：禁止左 / 禁止右 */
    {
        /* 用下半区黑重心判方向（官方模板实测：禁右箭杆在左下 kdx_bot<0，
         * 禁左箭杆在右下 kdx_bot>0，差 2~3 格；整体重心被红斜杠稀释不可靠）。 */
        if (kdx_bot < 0) { *id = SIGN_NO_RIGHT; *conf = 84; }
        else             { *id = SIGN_NO_LEFT;  *conf = 84; }
        return;
    }
    if (cr * 100 > total * 5)                   /* 红圆 + 白横杠 = 停止（黑像素少） */
    {
        *id = SIGN_STOP; *conf = 88; return;
    }

    *id = 0; *conf = 0;
}

/* 判定优先级（按真实匹配分，不靠脆弱的像素比例）：
 * 1) 现场标定模板 >= SAVED_MATCH_MIN  -> 采纳（最可信）
 * 2) 官方 PDF 默认模板 >= MATCH_THRESHOLD 且明显领先 -> 采纳
 * 3) 上面都没有把握才用颜色/形状启发式兜底
 * 关键修复：官方模板原本被启发式挡在后面，几乎永远轮不到。 */
static void Classify(int bx, int by, int bw, int bh, uint8_t *id, uint8_t *conf)
{
#if USE_TEMPLATE
    /* 0) ★识别库：8类x32张增强模板 NCC 是主判据。库没把握时才走下面的旧兜底。
     *    所有识别逻辑/阈值/模板都在 sign_recognition 库里，本处只调一行 API。 */
    BuildGraySignature(bx, by, bw, bh, g_graySig);
    SignRec::Result sr;
    if (SignRec::classify(g_graySig, &sr) && sr.id != 0)
    {
        if (sr.ambiguous78)   /* 库标记 7/8 难分，交给几何判据消歧 */
        {
            uint8_t hid = 0, hconf = 0;
            HeuristicClassify(bx, by, bw, bh, &hid, &hconf);
            if (hid == SIGN_NO_RIGHT || hid == SIGN_NO_LEFT)
            {
                *id = hid; *conf = hconf; return;
            }
        }
        *id = sr.id; *conf = (uint8_t)(sr.score * 100.0f); return;
    }

    /* 1) 旧方法：16x16 现场实物标定 */
    uint8_t savedId = 0, savedScore = 0, savedSecond = 0;
    char key[4] = "t0";
    for (uint8_t i = 1; i <= 8; i++)
    {
        uint8_t tpl[SIG_SIZE * SIG_SIZE];
        key[1] = (char)('0' + i);
        if (prefs.getBytes(key, tpl, sizeof(tpl)) == (size_t)sizeof(tpl))
        {
            uint8_t score = TemplateScore(g_sig, tpl);
            if (score > savedScore)
            {
                savedSecond = savedScore;
                savedScore = score; savedId = i;
            }
            else if (score > savedSecond) savedSecond = score;
        }
    }
    /* 须过阈值且明显领先次高，避免两个相似标志分数接近时选错 */
    if (savedId != 0 && savedScore >= SAVED_MATCH_MIN && savedScore >= savedSecond + SAVED_LEAD_MIN)
    {
        *id = savedId; *conf = savedScore; return;
    }

    /* 2) 官方 PDF 默认模板：取最高分，并要求领先次高 3 分，避免两个相似标志间抖动 */
    uint8_t defId = 0, defScore = 0, defSecond = 0;
    for (uint8_t i = 0; i < 8; i++)
    {
        uint8_t score = TemplateScore(g_sig, DEFAULT_TEMPLATE[i]);
        if (score > defScore)
        {
            defSecond = defScore;
            defScore = score; defId = i + 1;
        }
        else if (score > defSecond)
        {
            defSecond = score;
        }
    }
    if (defId != 0 && defScore >= MATCH_THRESHOLD && (defScore >= defSecond + OFFICIAL_LEAD_MIN))
    {
        *id = defId; *conf = defScore; return;
    }
#endif

    /* 3) 启发式兜底 */
    HeuristicClassify(bx, by, bw, bh, id, conf);
}

/* 当场抓一帧并生成特征：标定时用，保证"所见即所存"，不用上一帧的缓存 */
static bool CaptureSignature(uint8_t *sig, int *bx, int *by, int *bw, int *bh, int8_t *graySig = NULL)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == NULL) return false;
    DownsampleFrame(fb);
    esp_camera_fb_return(fb);
    if (!FindRedBox(bx, by, bw, bh)) return false;
    BuildSignature(*bx, *by, *bw, *bh, sig);
    if (graySig) BuildGraySignature(*bx, *by, *bw, *bh, graySig);
    return true;
}

/* ============ 真实样本采集（供离线训练） ============
 * PC 发 w1..w8 → 固件抓一帧，下发 80x60 RGB565（9600 字节）与红框坐标。
 * 训练脚本用与运行时完全相同的管线从这些数据提取特征，消除
 * "合成图 vs 真实摄像头"的域差距。采集期间暂停 AA55 帧。
 * 输出格式：
 *   CAP_START <id> <bx> <by> <bw> <bh>\n
 *   <9600 bytes RGB565, little-endian uint16 per pixel>\n
 *   CAP_END <id>\n
 */
static void CaptureRealSample(uint8_t id)
{
    g_holdFrames = true;   /* 先停帧，保证串口里只剩本次采集的数据 */
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == NULL)
    {
        Serial.println("CAP_ERR no frame");
        g_holdFrames = false;
        return;
    }
    DownsampleFrame(fb);
    /* 按与 DownsampleFrame 相同的 step4 位置取原始 RGB565（大端合成） */
    for (int y = 0; y < DETECT_H; y++)
    {
        int srcy = y * 4;
        for (int x = 0; x < DETECT_W; x++)
        {
            int off = (srcy * (int)fb->width + x * 4) * 2;
            if (off + 1 < (int)fb->len)
                g_capRGB[y * DETECT_W + x] = (uint16_t)((fb->buf[off] << 8) | fb->buf[off + 1]);
            else
                g_capRGB[y * DETECT_W + x] = 0;
        }
    }
    esp_camera_fb_return(fb);

    int bx, by, bw, bh;
    if (!FindRedBox(&bx, &by, &bw, &bh))
    {
        Serial.println("CAP_ERR no red box - adjust sign then retry");
        g_holdFrames = false;
        return;
    }
    Serial.printf("CAP_START %d %d %d %d %d\n", id, bx, by, bw, bh);
    Serial.write((const uint8_t *)g_capRGB, DETECT_W * DETECT_H * 2);
    Serial.printf("\nCAP_END %d\n", id);
    g_holdFrames = false;
}

static void SendFrame(uint8_t id, uint8_t conf)
{
    uint8_t checksum = (uint8_t)(0xAA + 0x55 + id + conf);
    Serial.write((uint8_t)0xAA);
    Serial.write((uint8_t)0x55);
    Serial.write(id);
    Serial.write(conf);
    Serial.write(checksum);
}

static void ProcessFrame(void)
{
    if (g_holdFrames) return;   /* w 命令采集中：不发二进制帧，防止污染图像数据 */
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == NULL) return;

    int bx, by, bw, bh;
    uint8_t id = 0, conf = 0;
    DownsampleFrame(fb);
#if (WIFI_MONITOR_ENABLE != 0)
    WmUpdateJpeg(fb);           /* 把当前帧转 JPEG 供网页视频流；不影响 RGB565 识别 */
#endif
    esp_camera_fb_return(fb);

    if (FindRedBox(&bx, &by, &bw, &bh))
    {
        g_lastBx = bx; g_lastBy = by; g_lastBw = bw; g_lastBh = bh;
        BuildSignature(bx, by, bw, bh, g_sig);
        memcpy(g_lastSig, g_sig, sizeof(g_sig));
        g_hasSig = 1;
#if (CNN_CLASSIFY_ENABLE != 0)
        /* ★新方案：红框四角 -> 透视矫正 32x32 正视图 -> 微缩 CNN -> STM32 编号 */
        static uint8_t cnn_rgb[32 * 32 * 3];
        if (g_cnnReady && cnn_rectify32(cnn_rgb))
        {
            float logits[CNN_CLS];
            int cls = cnn_predict(cnn_rgb, logits);
            id = (uint8_t)(cls + 1);              /* 索引 0..7 -> STM32 编号 1..8 */
            conf = (uint8_t)cnn_confidence(logits);
        }
        else if (g_cnnReady)
        {
            id = 0; conf = 0;                     /* 矫正失败不猜，避免误触发 */
        }
        else
        {
            Classify(bx, by, bw, bh, &id, &conf); /* PSRAM 分配失败，退回旧方案 */
        }
#else
        Classify(bx, by, bw, bh, &id, &conf);
#endif
        /* 置信度门槛：低置信度直接当无标志，不参与防抖计数 */
        if (id != 0 && conf < CNN_CONF_MIN) { id = 0; conf = 0; }
    }

    /* ESP32 侧多帧确认，进一步抑制误识别 */
    if (id != 0 && id == g_candidate)
    {
        g_candidateCount++;
        if (conf < g_candidateConf) g_candidateConf = conf;
    }
    else
    {
        g_candidate = id;
        g_candidateCount = (id != 0) ? 1 : 0;
        g_candidateConf = conf;
    }

    if (g_candidateCount >= STABLE_FRAMES)
    {
        uint32_t now = millis();
        uint8_t idx = (uint8_t)(g_candidate - 1);   /* id 1..8 -> 0..7 */
        if (idx < 8 && (now < g_cooldownUntil[idx] || now < g_anyCooldownUntil))
        {
            SendFrame(0, 0);                        /* 同类或全局冷却中，抑制重复触发 */
        }
        else
        {
            SendFrame(g_candidate, g_candidateConf);
            if (idx < 8) g_cooldownUntil[idx] = now + SAME_SIGN_COOLDOWN_MS;
            g_anyCooldownUntil = now + ANY_TRIGGER_COOLDOWN_MS;
        }
    }
    else
    {
        SendFrame(0, 0);
    }

#if (WIFI_MONITOR_ENABLE != 0)
    /* 网页显示用：8 帧滑动窗口投票，只显示多数票的稳定标志。
     * 红框在低分辨率下偶发漏检，单帧直显会来回跳，看起来像"错误率很高"。
     * 注意：这里只影响网页展示；发给 STM32 的执行判定仍是上面的 5 帧确认 + 冷却。 */
    g_dispHist[g_dispIdx] = id;
    g_dispIdx = (uint8_t)((g_dispIdx + 1) % DISP_WINDOW);
    {
        uint8_t votes[9] = {0};
        for (int i = 0; i < DISP_WINDOW; i++)
            if (g_dispHist[i] != 0) votes[g_dispHist[i]]++;
        uint8_t bestId = 0, bestN = 0;
        for (int i = 1; i <= 8; i++)
        {
            if (votes[i] > bestN) { bestN = votes[i]; bestId = (uint8_t)i; }
        }
        g_dispSign = (bestN >= DISP_MIN_VOTE) ? bestId : 0;
    }
    WmSetSign(g_dispSign, conf, (uint8_t)(g_hasSig ? 1 : 0),
              g_lastBx, g_lastBy, g_lastBw, g_lastBh);
#endif
}

/* 串口诊断：把摄像头当前 80x60 网格的颜色分布以 ASCII 打印出来。
 * 敲 p 命令时一并输出，用来判断 SIG:0 是"没看到红框"还是"红框太弱/太偏"。 */
static void DumpDiagnostics(void)
{
    /* 原始帧诊断：直接打印摄像头缓冲前若干字节与格式，判断 RGB565 是否被当 JPEG 误读 */
    camera_fb_t *raw = esp_camera_fb_get();
    if (raw != NULL)
    {
        Serial.printf("FB fmt=%d w=%d h=%d len=%u\n", (int)raw->format, raw->width, raw->height,
                      (unsigned int)raw->len);
        Serial.print("RAW ");
        for (int i = 0; i < 24 && i < (int)raw->len; i++) Serial.printf("%02X ", raw->buf[i]);
        Serial.println();
        /* 中心点：同时按小端/大端解析，看哪个像正常颜色 */
        int cx = raw->width / 2, cy = raw->height / 2;
        int off = (cy * (int)raw->width + cx) * 2;
        if (off + 1 < (int)raw->len)
        {
            uint16_t le = raw->buf[off] | (raw->buf[off + 1] << 8);
            uint16_t be = (raw->buf[off] << 8) | raw->buf[off + 1];
            Serial.printf("CENTER b0=%02X b1=%02X LE=%04X(R%3d G%3d B%3d) BE=%04X(R%3d G%3d B%3d)\n",
                          raw->buf[off], raw->buf[off + 1],
                          le, R5(le), G6(le), B5(le), be, R5(be), G6(be), B5(be));
        }
        esp_camera_fb_return(raw);
    }

    int rc = 0, bc = 0, yc = 0, wc = 0, dc = 0;
    int rminx = DETECT_W, rminy = DETECT_H, rmaxx = -1, rmaxy = -1;
    for (int i = 0; i < DETECT_W * DETECT_H; i++)
    {
        int x = i % DETECT_W, y = i / DETECT_W;
        if (g_red[i])
        {
            rc++;
            if (x < rminx) rminx = x;
            if (x > rmaxx) rmaxx = x;
            if (y < rminy) rminy = y;
            if (y > rmaxy) rmaxy = y;
        }
        else if (g_blue[i]) bc++;
        else if (g_yellow[i]) yc++;
        else if (g_white[i]) wc++;
        else if (g_gray[i] < 70) dc++;
    }
    Serial.printf("STAT red=%d blue=%d yellow=%d white=%d dark=%d\n", rc, bc, yc, wc, dc);
    if (rmaxx >= 0)
        Serial.printf("RED_BOX x=%d..%d y=%d..%d\n", rminx, rmaxx, rminy, rmaxy);
    else
        Serial.println("RED_BOX none");

    int bx, by, bw, bh;
    if (FindRedBox(&bx, &by, &bw, &bh))
        Serial.printf("STRICT_BOX x=%d y=%d w=%d h=%d\n", bx, by, bw, bh);
    else
        Serial.println("STRICT_BOX none");

    Serial.println("VIEW 40x20 (R red / B blue / Y yellow / W white / # dark / . gray)");
    for (int y = 0; y < 20; y++)
    {
        char line[41];
        for (int x = 0; x < 40; x++)
        {
            int i = (y * 3) * DETECT_W + (x * 2);
            char c = '.';
            if (g_red[i]) c = 'R';
            else if (g_blue[i]) c = 'B';
            else if (g_yellow[i]) c = 'Y';
            else if (g_white[i]) c = 'W';
            else if (g_gray[i] < 70) c = '#';
            line[x] = c;
        }
        line[40] = 0;
        Serial.println(line);
    }
    Serial.println("END_VIEW");
}

/* ================= 现场标定串口命令 ================= */
static void HandleCommand(String cmd)
{
    cmd.trim();
    if (cmd.length() == 0) return;

#if (WIFI_MONITOR_ENABLE != 0)
    /* STM32 发来的循迹遥测帧 $T,raw,nw,err,servo,l,r,state,sign,conf* —— 优先拦截，
     * 不能让它落到后面被当成数字标定命令。 */
    if (cmd.charAt(0) == '$')
    {
        WmParseTelemetry(cmd.c_str());
        return;
    }
#endif

    /* w1..w8：真实样本采集，优先于其它命令解析 */
    if (cmd.length() == 2 && cmd.charAt(0) == 'w' &&
        cmd.charAt(1) >= '1' && cmd.charAt(1) <= '8')
    {
        CaptureRealSample((uint8_t)(cmd.charAt(1) - '0'));
        return;
    }

    int n = 0;
    if (cmd.length() == 1 && cmd.charAt(0) >= '1' && cmd.charAt(0) <= '8')
    {
        n = cmd.charAt(0) - '0';                 /* 简写：直接敲 1..8 */
    }
    else if (cmd.charAt(0) == 't' && cmd.length() >= 2)
    {
        n = cmd.charAt(1) - '0';                 /* 兼容旧写法 t1..t8 */
    }

    if (n >= 1 && n <= 8)
    {
        uint8_t fresh[SIG_SIZE * SIG_SIZE];
        int8_t freshGray[GRAY_SIZE * GRAY_SIZE];
        int bx, by, bw, bh;
        if (!CaptureSignature(fresh, &bx, &by, &bw, &bh, freshGray))
        {
            Serial.println("ERR: no red box in view, adjust sign then retry");
        }
        else
        {
            /* 同时存旧颜色模板 tN 和新灰度模板 gN */
            char key[4] = "t0";
            key[1] = (char)('0' + n);
            prefs.putBytes(key, fresh, sizeof(fresh));
            /* ★存入识别库的现场模板（独立 NVS 命名空间）；旧 gN 仅留作诊断对照 */
            SignRec::storeOnSite((uint8_t)n, freshGray);
            char gkey[4] = "g0";
            gkey[1] = (char)('0' + n);
            prefs.putBytes(gkey, freshGray, sizeof(freshGray));
            /* 当场自校验：这张图对自己灰度模板的 NCC，应接近 1.0；
             * 若和别号官方灰度模板更像，提示编号可能错 */
            uint8_t nearId = 0; float nearBest = -2, nearRunner = -2;
            for (uint8_t i = 0; i < 8; i++)
            {
                float sc = GrayNCC(freshGray, DEFAULT_GRAY[i]);
                if (sc > nearBest) { nearRunner = nearBest; nearBest = sc; nearId = i + 1; }
                else if (sc > nearRunner) nearRunner = sc;
            }
            Serial.printf("TEMPLATE_SAVED %d  box=%d,%d %dx%d\n", n, bx, by, bw, bh);
            Serial.printf("GRAY saved: self~%.2f  nearest official=%d (%.2f)  runner=%.2f\n",
                          GrayNCC(freshGray, freshGray), nearId, nearBest, nearRunner);
            if (nearId != n && nearBest >= nearRunner + 0.03f)
                Serial.printf("WARN: picture looks like official %d, not %d - check number!\n", nearId, n);
            uint8_t bestScore;
            uint8_t bestId = MatchOfficialAll(fresh, &bestScore);
            Serial.printf("OLD-color looks like id=%d (score=%d)\n", bestId, bestScore);
            PrintSigASCII(fresh);
        }
    }
    else if (cmd == "v")
    {
        /* 现场预览：抓一帧，打印颜色分布、红框、16x16 特征与当前判定 */
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb != NULL)
        {
            DownsampleFrame(fb);
            esp_camera_fb_return(fb);
            int bx, by, bw, bh;
            Serial.println("=== LIVE VIEW ===");
            if (FindRedBox(&bx, &by, &bw, &bh))
            {
                Serial.printf("REDBOX x=%d y=%d w=%d h=%d\n", bx, by, bw, bh);
                BuildSignature(bx, by, bw, bh, g_sig);
                PrintSigASCII(g_sig);
                uint8_t id = 0, conf = 0, score = 0;
                uint8_t bestId = MatchOfficialAll(g_sig, &score);
                /* 现场模板最高分 */
                uint8_t savedId = 0, savedScore = 0, savedSecond = 0;
                char vk[4] = "t0";
                uint8_t vtpl[SIG_SIZE * SIG_SIZE];
                for (uint8_t i = 1; i <= 8; i++)
                {
                    vk[1] = (char)('0' + i);
                    if (prefs.getBytes(vk, vtpl, sizeof(vtpl)) == sizeof(vtpl))
                    {
                        uint8_t sc = TemplateScore(g_sig, vtpl);
                        if (sc > savedScore) { savedSecond = savedScore; savedScore = sc; savedId = i; }
                        else if (sc > savedSecond) savedSecond = sc;
                    }
                }
                /* 启发式原始结论 */
                uint8_t hid = 0, hconf = 0;
                HeuristicClassify(bx, by, bw, bh, &hid, &hconf);
                Classify(bx, by, bw, bh, &id, &conf);   /* 内部已填 g_graySig */
                /* ★识别库诊断：8 类增强模板分数，一眼看出库判定的依据 */
                SignRec::Result sr;
                SignRec::classify(g_graySig, &sr);
                Serial.printf("NOW classify=%d conf=%d  [%s]\n", id, conf, SignRec::version());
                Serial.printf("  LIB -> id=%d score=%.2f second=%d %.2f site=%d amb78=%d (need>=%.2f lead>=%.2f)\n",
                              sr.id, sr.score, sr.secondId, sr.secondScore,
                              sr.siteUsed ? 1 : 0, sr.ambiguous78 ? 1 : 0,
                              SR_ACCEPT_MIN, SR_LEAD_MIN);
                Serial.print("  LIB scores:");
                for (int c = 1; c <= 8; c++) Serial.printf(" %d=%.2f", c, sr.classScore[c]);
                Serial.println();
                Serial.printf("  old saved -> %d score=%d second=%d (need>=%d lead>=%d)\n",
                              savedId, savedScore, savedSecond, SAVED_MATCH_MIN, SAVED_LEAD_MIN);
                Serial.printf("  old official -> %d score=%d (need>=%d)\n", bestId, score, MATCH_THRESHOLD);
                Serial.printf("  heuristic -> %d conf=%d (fallback)\n", hid, hconf);
                /* 原始判据：红763蓝黄白深像素数 + 白左右/上下 + 黑箭头重心kdx */
                Serial.printf("  HEUR raw: cr=%d cb=%d cy=%d cw=%d cd=%d | wl=%d wr=%d wu=%d wd=%d | kdx=%.1f kdx_bot=%.1f knb=%d total=%d\n",
                              g_dbg_cr, g_dbg_cb, g_dbg_cyc, g_dbg_cw, g_dbg_cd,
                              g_dbg_wl, g_dbg_wr, g_dbg_wu, g_dbg_wd,
                              g_dbg_kdx, g_dbg_kdx_bot, g_dbg_kn_bot, g_dbg_total);
            }
            else
            {
                Serial.println("REDBOX none - camera sees no red sign");
            }
            int rc = 0, bc = 0, yc = 0, wc = 0, dc = 0;
            for (int i = 0; i < DETECT_W * DETECT_H; i++)
            {
                if (g_red[i]) rc++;
                else if (g_blue[i]) bc++;
                else if (g_yellow[i]) yc++;
                else if (g_white[i]) wc++;
                else if (g_gray[i] < 70) dc++;
            }
            Serial.printf("STAT red=%d blue=%d yellow=%d white=%d dark=%d\n", rc, bc, yc, wc, dc);
            Serial.println("=== END VIEW ===");
        }
    }
    else if (cmd == "s")
    {
        /* 查看 Preferences 里每个模板的真实内容 */
        Serial.println("=== SAVED TEMPLATES ===");
        char key[4] = "t0";
        uint8_t tmp[SIG_SIZE * SIG_SIZE];
        int any = 0;
        for (int i = 1; i <= 8; i++)
        {
            key[1] = (char)('0' + i);
            bool hasColor = (prefs.getBytes(key, tmp, sizeof(tmp)) == sizeof(tmp));
            int8_t gtk[GRAY_SIZE * GRAY_SIZE];
            bool hasGray = SignRec::loadOnSite((uint8_t)i, gtk);   /* 现场模板存在库命名空间 */
            if (hasColor || hasGray)
            {
                any = 1;
                if (hasGray)
                {
                    uint8_t nearId = 0; float nearBest = -2;
                    for (uint8_t j = 0; j < 8; j++)
                    {
                        float sc = GrayNCC(gtk, DEFAULT_GRAY[j]);
                        if (sc > nearBest) { nearBest = sc; nearId = j + 1; }
                    }
                    Serial.printf("--- slot %d [GRAY] looks like official %d (ncc=%.2f) %s ---\n",
                                  i, nearId, nearBest, (nearId == i) ? "" : "<== CHECK NUMBER");
                }
                if (hasColor)
                {
                    uint8_t score = 0;
                    uint8_t bestId = MatchOfficialAll(tmp, &score);
                    Serial.printf("--- slot %d [color] looks like official %d (score=%d) checksum=%u ---\n",
                                  i, bestId, score, SigChecksum(tmp));
                    PrintSigASCII(tmp);
                }
            }
        }
        if (!any) Serial.println("NONE saved (running on heuristics + default templates)");
        Serial.println("=== END TEMPLATES ===");
    }
    else if (cmd == "c")
    {
        prefs.clear();           /* 主程序旧颜色模板 t1..t8 / g1..g8 */
        SignRec::clearOnSite();  /* 识别库的现场模板（独立命名空间） */
        Serial.println("TEMPLATES_CLEARED (lib site templates cleared too)");
    }
    else if (cmd == "l")
    {
        Serial.println("TEMPLATES (saved slot -> looks like):");
        char key[4] = "t0";
        uint8_t tmp[SIG_SIZE * SIG_SIZE];
        for (int i = 1; i <= 8; i++)
        {
            key[1] = (char)('0' + i);
            if (prefs.getBytes(key, tmp, sizeof(tmp)) == sizeof(tmp))
            {
                uint8_t score = 0;
                uint8_t bestId = MatchOfficialAll(tmp, &score);
                Serial.printf("  slot %d -> %d (score=%d chk=%u)%s\n", i, bestId, score,
                              SigChecksum(tmp), (bestId != i) ? "  <== WRONG SLOT" : "");
            }
        }
        Serial.println("IDs: 1stop 2straight 3left 4right 5crosswalk 6children 7NO-RIGHT 8NO-LEFT");
    }
    else if (cmd == "p")
    {
        Serial.printf("SIG:%d RAW:%d CONF:%d\n", g_hasSig, g_candidate, g_candidateConf);
        DumpDiagnostics();
    }
    else if (cmd == "h" || cmd == "?")
    {
        Serial.println("CMD 1..8=save  w1..w8=capture real sample  v=live  s=show  l=list  p=diag  x=force  c=clear");
        Serial.println("IDs 1stop 2straight 3left 4right 5crosswalk 6children 7NO-RIGHT 8NO-LEFT");
    }
    else if (cmd == "x")
    {
        uint8_t id = 0, conf = 0;
        if (g_hasSig) HeuristicClassify(g_lastBx, g_lastBy, g_lastBw, g_lastBh, &id, &conf);
        SendFrame(id, conf);
    }
}

void setup()
{
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);   /* 参考厂家例程，防弱供电复位 */
    Serial.begin(SIGN_BAUD, SERIAL_8N1, 3, 1);   /* RX=GPIO3, TX=GPIO1 */
    Serial.setDebugOutput(false);
    prefs.begin("signs", false);
    g_cameraReady = InitCamera();
    g_lastFrameMs = millis();
#if (CNN_CLASSIFY_ENABLE != 0)
    if (!cnn_init()) g_cnnReady = 0;   /* PSRAM 分配失败则退回原识别路径 */
    else g_cnnReady = 1;
#endif
#if (WIFI_MONITOR_ENABLE != 0)
    WmInit();                   /* 连 WiFi + 开 HTTP 服务；失败不影响识别主流程 */
#endif
}

void loop()
{
    static String cmd = "";

    if (!g_cameraReady)
    {
        delay(1000);
        g_cameraReady = InitCamera();
        return;
    }

    uint32_t now = millis();
    if ((now - g_lastFrameMs) >= FRAME_INTERVAL_MS)
    {
        g_lastFrameMs = now;
        ProcessFrame();
    }

#if (WIFI_MONITOR_ENABLE != 0)
    WmHttpPoll();               /* 非阻塞 HTTP 轮询：网页/视频流/JSON 状态 */
#endif

    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r')
        {
            HandleCommand(cmd);
            cmd = "";
        }
        else if (cmd.length() < 24)
        {
            cmd += c;
        }
    }
}
