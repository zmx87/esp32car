#ifndef TINY_CNN_INFER_H
#define TINY_CNN_INFER_H
/*
 * 微缩 CNN 推理（纯 C，float32），与 cnn_pipeline/train_cnn_numpy.py 严格对应。
 * 输入：32x32x3 RGB，范围 [-1,1]，NHWC 之外的 CHW 由本文件内部转换。
 * 网络：Conv1(3->8,s1) -> Conv2(8->16,s2) -> Conv3(16->32,s2) -> GAP -> FC(32->8)
 * 输出：8 类 logits，索引 0..7 对应 STM32 编号 1..8。
 */
#include <math.h>
#include "tiny_cnn_weights.h"

#define CNN_IN  32
#define CNN_C1  8
#define CNN_C2  16
#define CNN_C3  32
#define CNN_CLS 8

/* 推理工作缓冲：从 PSRAM 分配（ESP32 DRAM 紧张，摄像头+WiFi 已占大部分）。
 * 需在 setup() 调 cnn_init() 一次。分段：x(3072) a1(8192) a2(4096) a3(2048)。 */
static float *cnn_pool = NULL;
static float *cnn_x = NULL, *cnn_a1 = NULL, *cnn_a2 = NULL, *cnn_a3 = NULL;
static float cnn_gap [CNN_C3];
static float cnn_logits[CNN_CLS];

static int cnn_init(void)
{
    const int total = 3 * 32 * 32 + CNN_C1 * 32 * 32 + CNN_C2 * 16 * 16 + CNN_C3 * 8 * 8;
    cnn_pool = (float *)ps_malloc(total * sizeof(float));
    if (!cnn_pool) return 0;
    cnn_x  = cnn_pool;
    cnn_a1 = cnn_x  + 3 * 32 * 32;
    cnn_a2 = cnn_a1 + CNN_C1 * 32 * 32;
    cnn_a3 = cnn_a2 + CNN_C2 * 16 * 16;
    return 1;
}

/* CHW 索引: c*H*W + h*W + w */
static inline float cnn_conv_at(const float *in, int C, int H, int W,
                                int c, int h, int w)
{
    if (h < 0 || h >= H || w < 0 || w >= W) return 0.0f;
    return in[c * H * W + h * W + w];
}

/* 卷积层：in(C,H,W) -> out(OC,OH,OW)，3x3，pad1，stride
 * w: (OC, C*9) 行主序；b: (OC,) */
static void cnn_conv(const float *in, int C, int H, int W,
                     const float *w, const float *b, int OC, int stride,
                     float *out, int OH, int OW)
{
    for (int oc = 0; oc < OC; oc++)
    {
        const float *wo = w + oc * C * 9;
        float bias = b[oc];
        for (int oh = 0; oh < OH; oh++)
        {
            for (int ow = 0; ow < OW; ow++)
            {
                int ih = oh * stride, iw = ow * stride;
                float acc = bias;
                for (int c = 0; c < C; c++)
                {
                    for (int kh = 0; kh < 3; kh++)
                    {
                        for (int kw = 0; kw < 3; kw++)
                        {
                            float v = cnn_conv_at(in, C, H, W, c, ih + kh - 1, iw + kw - 1);
                            if (v != 0.0f) acc += v * wo[c * 9 + kh * 3 + kw];
                        }
                    }
                }
                if (acc < 0.0f) acc = 0.0f;   /* ReLU */
                out[oc * OH * OW + oh * OW + ow] = acc;
            }
        }
    }
}

/**
 * 运行 CNN 推理。
 * rgb: 32*32*3 的 RGB 数据，每通道 0..255（uint8），NHWC 或按 r,g,b 交错。
 * logits_out: 输出 8 个 logits（可传 cnn_logits 之外的缓冲，或 NULL 用内部）。
 * 返回：预测类别索引 0..7（对应 STM32 编号 1..8）。
 */
static int cnn_predict(const uint8_t *rgb, float *logits_out)
{
    /* NHWC uint8 -> CHW float [-1,1] */
    for (int h = 0; h < 32; h++)
    {
        for (int w = 0; w < 32; w++)
        {
            int i = (h * 32 + w) * 3;
            cnn_x[0 * 1024 + h * 32 + w] = (float)rgb[i + 0] * (2.0f / 255.0f) - 1.0f;
            cnn_x[1 * 1024 + h * 32 + w] = (float)rgb[i + 1] * (2.0f / 255.0f) - 1.0f;
            cnn_x[2 * 1024 + h * 32 + w] = (float)rgb[i + 2] * (2.0f / 255.0f) - 1.0f;
        }
    }
    cnn_conv(cnn_x, 3, 32, 32, conv1_w, conv1_b, CNN_C1, 1, cnn_a1, 32, 32);
    cnn_conv(cnn_a1, CNN_C1, 32, 32, conv2_w, conv2_b, CNN_C2, 2, cnn_a2, 16, 16);
    cnn_conv(cnn_a2, CNN_C2, 16, 16, conv3_w, conv3_b, CNN_C3, 2, cnn_a3, 8, 8);

    /* 全局平均池化 */
    for (int oc = 0; oc < CNN_C3; oc++)
    {
        float s = 0.0f;
        const float *p = cnn_a3 + oc * 64;
        for (int i = 0; i < 64; i++) s += p[i];
        cnn_gap[oc] = s / 64.0f;
    }
    /* FC: logits[i] = sum_oc fc_w[i*32+oc]*gap[oc] + fc_b[i] */
    float best = -1e30f; int best_i = 0;
    for (int i = 0; i < CNN_CLS; i++)
    {
        float acc = fc_b[i];
        for (int oc = 0; oc < CNN_C3; oc++)
            acc += fc_w[i * CNN_C3 + oc] * cnn_gap[oc];
        cnn_logits[i] = acc;
        if (acc > best) { best = acc; best_i = i; }
    }
    if (logits_out)
        for (int i = 0; i < CNN_CLS; i++) logits_out[i] = cnn_logits[i];
    return best_i;   /* 0..7 -> STM32 编号 1..8 */
}

/* softmax 置信度（0..100），取最大值 */
static int cnn_confidence(const float *logits)
{
    float mx = logits[0];
    for (int i = 1; i < CNN_CLS; i++) if (logits[i] > mx) mx = logits[i];
    float s = 0.0f, best = 0.0f;
    for (int i = 0; i < CNN_CLS; i++)
    {
        float e = expf(logits[i] - mx);
        s += e;
        if (e > best) best = e;
    }
    return (int)(best / s * 100.0f);
}

#endif
