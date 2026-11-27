/*
 * sign_recognition.h —— 标志识别库（对外 API）
 * ==================================================
 * 设计目标：识别算法、训练模板、阈值全部封装在库内；主固件只调本 API。
 * 以后改善识别效果，只需用 tools/augment_train.py 重新生成 sign_templates.h
 * 或微调本文件的阈值，不需要改动主状态机/串口协议/摄像头逻辑。
 *
 *  Train: 8 类 x 32 张增强样本（距离/平移/倾斜/亮度/对比度/色彩/噪声/模糊）
 *  Match: 32x32 归一化灰度 + 多模板 NCC 最近邻
 */
#ifndef SIGN_RECOGNITION_H
#define SIGN_RECOGNITION_H

#include <stdint.h>

/* 允许现场微调的阈值（只改这里，不动主逻辑） */
#define SR_ACCEPT_MIN      0.55f   /* 最低 NCC，低于此值返回 id=0（不猜） */
#define SR_LEAD_MIN        0.03f   /* 第一名领先第二名的最小差值 */
#define SR_SITE_MIN        0.75f   /* 现场标定模板采纳阈值 */
#define SR_SITE_BONUS      0.03f   /* 现场模板需比库内最佳高出的量 */

namespace SignRec {

static const int FEAT_SIZE = 32 * 32;   /* 1024 */
typedef int8_t Feature[FEAT_SIZE];

struct Result {
    uint8_t id;             /* 最终 id: 0=无把握, 1..8 */
    uint8_t secondId;       /* 次名 id */
    float   score;          /* 最终 NCC (-1..1) */
    float   secondScore;    /* 次名 NCC */
    float   classScore[9];  /* 每类的最高 NCC（1..8） */
    bool    siteUsed;       /* 是否采用了现场标定模板 */
    bool    ambiguous78;    /* 前两名是 7/8 且极接近，建议外部几何消歧 */
};

/* 从 32x32 原始灰度(0..255)构造归一化 int8 特征（减均值/除标准差） */
void buildFeature(const uint8_t *gray32, Feature out);

/* 用增强模板库 + 可选的现场标定模板分类。返回 false 表示特征无效。 */
bool classify(const Feature f, Result *out);

/* 现场标定：把当前特征存/取到独立 NVS 命名空间 "signlib" */
void storeOnSite(uint8_t id, const Feature f);
bool loadOnSite(uint8_t id, Feature f);
void clearOnSite(void);

/* 库版本信息（供 v 命令显示） */
const char *version(void);

}  /* namespace SignRec */

#endif /* SIGN_RECOGNITION_H */
