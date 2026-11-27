/*
 * sign_recognition.cpp —— 标志识别库实现
 * ==================================================
 * 所有识别逻辑与模板数据都在本文件 + sign_templates.h 内。
 * 主固件不感知算法细节，只调用 sign_recognition.h 的 API。
 */
#include "sign_recognition.h"
#include "sign_templates.h"

#include <Preferences.h>
#include <math.h>
#include <string.h>

namespace SignRec {

static Preferences _prefs;
static bool _prefsOpen = false;

static void openPrefs(void)
{
    if (!_prefsOpen) {
        _prefs.begin("signlib", false);   /* 独立命名空间，不与主程序的颜色模板冲突 */
        _prefsOpen = true;
    }
}

/* ---------- 特征提取：32x32 灰度 -> 归一化 int8 ---------- */
void buildFeature(const uint8_t *gray32, Feature out)
{
    static float tmp[FEAT_SIZE];   /* 4KB 放静态区，避免任务栈紧张 */
    float sum = 0.0f;
    for (int i = 0; i < FEAT_SIZE; i++) {
        tmp[i] = (float)gray32[i];
        sum += tmp[i];
    }
    float mean = sum / FEAT_SIZE;
    float var = 0.0f;
    for (int i = 0; i < FEAT_SIZE; i++) {
        float d = tmp[i] - mean;
        var += d * d;
    }
    float sd = sqrtf(var / FEAT_SIZE);
    if (sd < 1.0f) sd = 1.0f;
    for (int i = 0; i < FEAT_SIZE; i++) {
        float z = (tmp[i] - mean) / sd * SR_SCALE_F;
        if (z > 127.0f) z = 127.0f;
        if (z < -127.0f) z = -127.0f;
        out[i] = (int8_t)z;
    }
}

/* ---------- NCC：两个已量化特征的点积 ---------- */
static float dotNCC(const int8_t *a, const int8_t *b)
{
    int32_t acc = 0;
    for (int i = 0; i < FEAT_SIZE; i++) {
        acc += (int32_t)a[i] * (int32_t)b[i];
    }
    return (float)acc / ((float)FEAT_SIZE * SR_SCALE_F * SR_SCALE_F);
}

/* 库内模板以 uint8 存（值 = int8 + 128），读取时还原 */
static float dotNCCStored(const int8_t *a, const uint8_t *bStored)
{
    int32_t acc = 0;
    for (int i = 0; i < FEAT_SIZE; i++) {
        acc += (int32_t)a[i] * ((int32_t)bStored[i] - 128);
    }
    return (float)acc / ((float)FEAT_SIZE * SR_SCALE_F * SR_SCALE_F);
}

/* ---------- 分类 ---------- */
bool classify(const Feature f, Result *out)
{
    if (f == NULL || out == NULL) return false;

    memset(out, 0, sizeof(Result));
    out->score = -2.0f;
    out->secondScore = -2.0f;
    for (int i = 0; i < 9; i++) out->classScore[i] = -2.0f;

    /* 1) 增强模板库：每类取最高 NCC（共 8x32=256 个模板） */
    for (int c = 0; c < SR_CLASS_COUNT; c++) {
        float best = -2.0f;
        for (int k = 0; k < SR_TPL_PER_CLASS; k++) {
            float sc = dotNCCStored(f, SR_TEMPLATES_U8[c][k]);
            if (sc > best) best = sc;
        }
        out->classScore[c + 1] = best;
    }

    uint8_t top = 0, second = 0;
    float topScore = -2.0f, secondScore = -2.0f;
    for (int c = 1; c <= 8; c++) {
        float sc = out->classScore[c];
        if (sc > topScore) {
            secondScore = topScore; second = top;
            topScore = sc; top = (uint8_t)c;
        } else if (sc > secondScore) {
            secondScore = sc; second = (uint8_t)c;
        }
    }

    /* 2) 现场标定模板（可选）：明显胜过库内最佳时才采用 */
    openPrefs();
    Feature site;
    for (int c = 1; c <= 8; c++) {
        char key[4] = "s0";
        key[1] = (char)('0' + c);
        if (_prefs.getBytes(key, site, FEAT_SIZE) == (size_t)FEAT_SIZE) {
            float sc = dotNCC(f, site);
            if (sc > out->classScore[c]) out->classScore[c] = sc;
            if (sc >= SR_SITE_MIN && sc >= topScore + SR_SITE_BONUS) {
                top = (uint8_t)c; topScore = sc;
            }
        }
    }

    out->id = top;
    out->secondId = second;
    out->score = topScore;
    out->secondScore = secondScore;

    /* 3) 低分不猜：交给主程序的多帧确认逻辑 */
    if (top == 0 || topScore < SR_ACCEPT_MIN) {
        out->id = 0;
        return true;
    }

    /* 4) 7/8 天生相似：前两名是 7/8 且分数接近，标记给外部做几何消歧 */
    if (((top == 7 && second == 8) || (top == 8 && second == 7)) &&
        (topScore - secondScore < 0.04f)) {
        out->ambiguous78 = true;
    }

    out->siteUsed = (topScore >= SR_SITE_MIN);
    return true;
}

/* ---------- 现场标定模板存取 ---------- */
void storeOnSite(uint8_t id, const Feature f)
{
    if (id < 1 || id > 8 || f == NULL) return;
    openPrefs();
    char key[4] = "s0";
    key[1] = (char)('0' + id);
    _prefs.putBytes(key, f, FEAT_SIZE);
}

bool loadOnSite(uint8_t id, Feature f)
{
    if (id < 1 || id > 8 || f == NULL) return false;
    openPrefs();
    char key[4] = "s0";
    key[1] = (char)('0' + id);
    return _prefs.getBytes(key, f, FEAT_SIZE) == (size_t)FEAT_SIZE;
}

void clearOnSite(void)
{
    openPrefs();
    _prefs.clear();   /* 只清 "signlib" 命名空间，主程序的 t/g 模板不受影响 */
}

const char *version(void)
{
    return "SR-lib v3 (8x32 augmented gray-NCC, 2026-11-24)";
}

}  /* namespace SignRec */
