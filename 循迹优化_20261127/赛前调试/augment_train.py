#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 说明：本文件仅作为 train_real.py 的同款特征提取依赖随工具链携带，勿单独运行
#      （直接运行会按合成图覆盖固件 sketch 里的 sign_templates.h）。
"""
标志识别特征库训练脚本（离线，在电脑上运行）================================================
以规则 PDF 官方 8 张标志图为基准，做多维度数据增强（距离/平移/倾斜/亮度/对比度/色彩/噪声/模糊），
每类生成 40 张样本，32 张入库存成 32x32 归一化灰度模板，8 张留出验证。

★关键（2026-11-24 修复）：特征提取必须与固件运行时完全同款，否则训练/推理特征空间错位。
  固件管线 = RGB565 → step4 降采样到 80x60(g_gray + g_redRel) → 相对色差红框 bbox →
             双线性采样 32x32 → (减均值/除标准差)*40 量化 int8 → NCC
  本脚本从 320x240 增强图开始，逐段模拟上面每一步。改动本脚本的红框阈值或采样方式时，
  必须同步修改 ESP32CAM_SignRecognition.ino（FindRedBox / GrayBilinear / DownsampleFrame）。

产物：
  ESP32CAM_SignRecognition/sign_templates.h   —— 供固件 #include 的特征库
  tools/train_report.txt                       —— 准确率/混淆矩阵报告
"""
import os
import random
import numpy as np
from PIL import Image, ImageFilter

# ---------------- 配置 ----------------
SRC_DIR = r"C:\Users\test\WorkBuddy\spaces\2026_11_24_12-11-27\ref\rules\signs"
ROOT = r"D:\car\code\ESP32CAM_SignRecognition"
SKETCH_DIR = os.path.join(ROOT, "ESP32CAM_SignRecognition")
OUT_HEADER = os.path.join(SKETCH_DIR, "sign_templates.h")
OUT_REPORT = os.path.join(ROOT, "tools", "train_report.txt")

SZ = 32            # 特征图边长（= 固件 GRAY_SIZE）
SCALE_F = 40       # 归一化量化尺度（= 固件 SR_SCALE_F）
W, H = 320, 240    # 模拟摄像头原图分辨率
STEP = 4           # 降采样步长（= 固件 DownsampleFrame step）
DW, DH = W // STEP, H // STEP   # 80 x 60 检测网格（= 固件 DETECT_W/H）
N_TOTAL = 40       # 每类生成样本数
N_TRAIN = 32       # 每类入库模板数
SEED = 20261124

# 红框参数——必须与固件 FindRedBox 一致
LIB_RED_MIN = 24   # = 固件 LIB_RED_MIN_PIXELS (80*60/200)

# ---------------- 工具 ----------------
def load_sign(cls_id):
    """读取官方标志图并裁掉白边（按红色像素边界）"""
    path = os.path.join(SRC_DIR, "sign_%d.png" % cls_id)
    img = Image.open(path).convert("RGB")
    a = np.array(img)
    m = (a[:, :, 0] > 140) & (a[:, :, 1] < 110) & (a[:, :, 2] < 110)
    ys, xs = np.where(m)
    if len(xs) > 10:
        img = img.crop((xs.min(), ys.min(), xs.max() + 1, ys.max() + 1))
    return img


def make_image(base, rng, nrng):
    """生成一张 320x240 增强样本图（含距离/平移/倾斜/亮度/对比度/色彩/噪声/模糊）"""
    gv = rng.randint(200, 255)
    bg = (gv, gv, gv)
    canvas = Image.new("RGB", (W, H), bg)

    # 距离：缩放
    sc = rng.uniform(0.50, 0.98)
    w = max(20, int(base.width * sc))
    h = max(20, int(base.height * sc))
    im = base.resize((w, h), Image.BILINEAR)

    # 倾斜角度
    im = im.rotate(rng.uniform(-14, 14), resample=Image.BILINEAR, expand=True, fillcolor=bg)

    # 高低 / 左右：平移
    px = (W - im.width) // 2 + rng.randint(-8, 8)
    py = (H - im.height) // 2 + rng.randint(-8, 8)
    canvas.paste(im, (px, py))

    # 光线：亮度 + 对比度
    a = np.array(canvas).astype(np.float32)
    a *= rng.uniform(0.45, 1.70)
    a = (a - 128.0) * rng.uniform(0.70, 1.40) + 128.0

    # 色彩：打印色差 / 白平衡偏移
    for c in range(3):
        a[:, :, c] *= rng.uniform(0.85, 1.15)

    # 噪声
    ns = rng.uniform(0, 13)
    if ns > 0:
        a += nrng.normal(0, ns, a.shape)

    a = np.clip(a, 0, 255).astype(np.uint8)
    im2 = Image.fromarray(a)

    # 模糊（运动/对焦）
    if rng.random() < 0.35:
        im2 = im2.filter(ImageFilter.GaussianBlur(rng.uniform(0.2, 1.2)))
    return np.array(im2)


def downsample(arr):
    """模拟固件 DownsampleFrame：step4 取点 → 80x60 灰度 + 相对色差红框掩码。
    灰度公式与固件一致：gray=(r*77+g*150+b*29)>>8。"""
    sm = arr[0:DH * STEP:STEP, 0:DW * STEP:STEP, :]
    r = sm[:, :, 0].astype(np.int16)
    g = sm[:, :, 1].astype(np.int16)
    b = sm[:, :, 2].astype(np.int16)
    gray = ((r * 77 + g * 150 + b * 29) >> 8).astype(np.uint8)
    red_rel = ((r > 50) & (r > g * 112 // 100 + 6) & (r > b * 112 // 100 + 6))
    return gray, red_rel


def find_red_box(red_rel):
    """模拟固件 FindRedBox：相对红框 bbox + 外扩1，返回 (x,y,w,h) 或 None"""
    ys, xs = np.where(red_rel)
    n = len(xs)
    if n < LIB_RED_MIN or len(xs) == 0:
        return None
    x0, x1 = int(xs.min()), int(xs.max()) + 1
    y0, y1 = int(ys.min()), int(ys.max()) + 1
    bw, bh = x1 - x0, y1 - y0
    if bw < 8 or bh < 8 or bw >= DW - 2 or bh >= DH - 2:
        return None
    if n * 100 < bw * bh * 4:
        return None
    x0 = max(0, x0 - 1); y0 = max(0, y0 - 1)
    x1 = min(DW, x1 + 1); y1 = min(DH, y1 + 1)
    return (x0, y0, x1 - x0, y1 - y0)


def bilinear_c(gray, bx, by, bw, bh):
    """模拟固件 GrayBilinear：center-aligned 双线性，边界 clamp，量化 uint8。"""
    out = np.zeros((SZ, SZ), dtype=np.float32)
    for sy in range(SZ):
        fy = (sy + 0.5) * bh / SZ - 0.5
        y0 = int(np.floor(fy)); wy1 = fy - y0; wy0 = 1.0 - wy1
        for sx in range(SZ):
            fx = (sx + 0.5) * bw / SZ - 0.5
            x0 = int(np.floor(fx)); wx1 = fx - x0; wx0 = 1.0 - wx1
            acc = 0.0
            for dy, wy in ((0, wy0), (1, wy1)):
                for dx, wx in ((0, wx0), (1, wx1)):
                    cx = max(0, min(DW - 1, bx + x0 + dx))
                    cy = max(0, min(DH - 1, by + y0 + dy))
                    acc += float(gray[cy, cx]) * wx * wy
            out[sy, sx] = acc
    return np.clip(out, 0, 255).astype(np.uint8)


def extract_feature(arr):
    """完整模拟固件特征提取：增强图 → 降采样 → 红框 → 双线性 → 归一化 int8"""
    gray, red_rel = downsample(arr)
    box = find_red_box(red_rel)
    if box is None:
        return None
    bx, by, bw, bh = box
    g32 = bilinear_c(gray, bx, by, bw, bh)
    v = g32.astype(np.float32).reshape(-1)
    mean = v.mean()
    sd = ((v - mean) ** 2).mean() ** 0.5
    if sd < 1.0:
        sd = 1.0
    q = np.clip(((v - mean) / sd * SCALE_F).astype(np.int8), -127, 127).astype(np.int8)
    return q.reshape(SZ, SZ)


def ncc(a, b):
    """与固件 dotNCCStored 一致"""
    acc = int(np.sum(a.astype(np.int32) * b.astype(np.int32)))
    return acc / float(SZ * SZ * SCALE_F * SCALE_F)


# ---------------- 训练 ----------------
def main():
    os.makedirs(os.path.dirname(OUT_HEADER), exist_ok=True)
    os.makedirs(os.path.dirname(OUT_REPORT), exist_ok=True)

    bases = [load_sign(i) for i in range(1, 9)]
    rng = random.Random(SEED)
    noise_rng = np.random.default_rng(SEED)

    samples = []   # samples[cls-1] = list of 40 features
    fail_stats = {}
    for cls in range(1, 9):
        feats = []
        tries = 0
        while len(feats) < N_TOTAL and tries < N_TOTAL * 30:
            tries += 1
            img = make_image(bases[cls - 1], rng, noise_rng)
            q = extract_feature(img)
            if q is None:
                fail_stats[cls] = fail_stats.get(cls, 0) + 1
                continue
            feats.append(q)
        if len(feats) < N_TOTAL:
            raise RuntimeError("class %d only generated %d samples" % (cls, len(feats)))
        samples.append(feats)
        print("class %d: generated %d samples (%d tries, %d rejected)" %
              (cls, len(feats), tries, fail_stats.get(cls, 0)))

    # 划分训练/留出（每类固定种子打乱）
    train, test = [], []
    for cls in range(8):
        idx = list(range(N_TOTAL))
        random.Random(SEED + cls).shuffle(idx)
        train.append([samples[cls][k] for k in idx[:N_TRAIN]])
        test.append([samples[cls][k] for k in idx[N_TRAIN:]])

    # ---------------- 验证 ----------------
    preds = []
    scores = []
    for cls in range(8):
        row_p, row_s = [], []
        for q in test[cls]:
            sc = [max(ncc(q, t) for t in train[c]) for c in range(8)]
            row_p.append(int(np.argmax(sc)))
            row_s.append(max(sc))
        preds.append(row_p)
        scores.append(row_s)

    lines = []
    lines.append("标志识别特征库训练报告")
    lines.append("生成时间种子: %d" % SEED)
    lines.append("每类生成 %d 张，入库 %d 张，留出 %d 张" %
                 (N_TOTAL, N_TRAIN, N_TOTAL - N_TRAIN))
    lines.append("★特征提取与固件完全同款：320x240→step4/80x60→相对红框→双线性32x32→归一化int8")
    lines.append("扰动维度: 距离0.50~0.98 高低/左右±8px 倾斜±14deg "
                 "亮度0.45~1.70 对比0.70~1.40 通道0.85~1.15 噪声0~13 模糊0.2~1.2")
    lines.append("")
    correct = 0
    total = 0
    for cls in range(8):
        ok = sum(1 for p in preds[cls] if p == cls)
        correct += ok
        total += len(preds[cls])
        lines.append("class %d: %d/%d correct, min_score=%.3f  preds=%s" %
                     (cls + 1, ok, len(preds[cls]), min(scores[cls]),
                      [p + 1 for p in preds[cls]]))
    lines.append("")
    lines.append("TOTAL: %d/%d = %.1f%%" % (correct, total, 100.0 * correct / total))
    lines.append("")
    lines.append("混淆矩阵 (行=真实, 列=预测):")
    lines.append("     " + " ".join("%4d" % (j + 1) for j in range(8)))
    for i in range(8):
        row = [sum(1 for p in preds[i] if p == j) for j in range(8)]
        lines.append("  %d " % (i + 1) + " ".join("%4d" % v for v in row))
    conf78 = sum(1 for p in preds[6] if p == 7) + sum(1 for p in preds[7] if p == 6)
    lines.append("")
    lines.append("7<->8 混淆数: %d / 16" % conf78)
    report = "\n".join(lines) + "\n"
    open(OUT_REPORT, "w", encoding="utf-8").write(report)
    print("\n" + report)

    # ---------------- 生成 C 头文件（uint8 存储，值 = int8 + 128） ----------------
    h = []
    h.append("/* 自动生成，勿手工编辑 —— 由 tools/augment_train.py 生成 */")
    h.append("/* 标志识别特征库：8 类 x %d 张增强样本，32x32 归一化灰度 int8 */" % N_TRAIN)
    h.append("/* ★特征提取与固件同款：step4/80x60→相对红框→双线性32x32，详见 train_report.txt */")
    h.append("#ifndef SIGN_TEMPLATES_H")
    h.append("#define SIGN_TEMPLATES_H")
    h.append("#include <stdint.h>")
    h.append("#define SR_CLASS_COUNT     8")
    h.append("#define SR_TPL_PER_CLASS   %d" % N_TRAIN)
    h.append("#define SR_FEAT_SIZE      %d" % (SZ * SZ))
    h.append("#define SR_SCALE_F        %d" % SCALE_F)
    h.append("/* 每个值 = 归一化灰度 int8 + 128；库中读取时减 128 还原 */")
    h.append("static const uint8_t SR_TEMPLATES_U8[SR_CLASS_COUNT][SR_TPL_PER_CLASS][SR_FEAT_SIZE] = {")
    for cls in range(8):
        h.append("  { /* class %d */" % (cls + 1))
        for k in range(N_TRAIN):
            h.append("    {")
            # 必须 flatten：二维数组直接 tolist() 会得到嵌套列表带方括号，C 编译失败
            vals = (train[cls][k].astype(np.int16) + 128).reshape(-1).tolist()
            for s in range(0, SZ * SZ, 16):
                h.append("      " + ",".join(str(v) for v in vals[s:s + 16]) + ",")
            h.append("    },")
        h.append("  },")
    h.append("};")
    h.append("#endif /* SIGN_TEMPLATES_H */")
    open(OUT_HEADER, "w", encoding="utf-8").write("\n".join(h) + "\n")

    print("WROTE %s (%d bytes)" % (OUT_HEADER, os.path.getsize(OUT_HEADER)))
    print("WROTE %s" % OUT_REPORT)


if __name__ == "__main__":
    main()
