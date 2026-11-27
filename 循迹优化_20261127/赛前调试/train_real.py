#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
真实样本训练脚本 ===============================================================
从本目录 real_samples/<id>/*.png 读取 ESP32-CAM 实拍的 80x60 RGB 图，
8 类统一训练（不再只挑 2/4/7/8），用与固件完全同款的管线提取 int8 特征，
生成新的 sign_templates.h 直接写回固件 sketch 目录。

为什么需要它：
  合成图再怎么做增强，也覆盖不了真实摄像头 + 真实打印 + 场地光照的分布
  （2026-11-24 实测：离线 95%，实机 2/4/7/8 仍大量误判）。
  本脚本用真实样本直接替换对应类的模板，从根上消除域差距。

管线一致性（全部复用 augment_train.py 的实现，与固件同款）：
  80x60 RGB -> gray=(r*77+g*150+b*29)>>8, redRel=(r>50 & r>g*112/100+6 & r>b*112/100+6)
  -> 相对红框 bbox -> 双线性采样 32x32 -> (v-mean)/sd*40 -> int8

样本不足 32 张的类，自动用合成增强图补足；8 类统一走同一套体系。
生成前自动备份旧库为 sign_templates_synth_backup.h（可随时回退）。

用法：
    python train_real.py
    python train_real.py <样本目录> <输出头文件>
"""
import os
import sys
import random
import shutil

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
# 固件 sketch 目录：产物 sign_templates.h 必须写回这里，固件编译时才能纳入
SKETCH = r"D:\car\code\ESP32CAM_SignRecognition\ESP32CAM_SignRecognition"
sys.path.insert(0, HERE)
import augment_train as aug   # 与本脚本同目录，复用固件同款提取函数，避免两套实现漂移

DW, DH = 80, 60
SZ = aug.SZ
SCALE_F = aug.SCALE_F
N_TPL = aug.N_TRAIN          # 32
MIN_REAL = 8                 # 少于该数量的类不用真实样本，防止过拟合


def real_feature(img):
    """80x60 PIL RGB 图 -> int8[32,32] 特征；无红框返回 None"""
    a = np.asarray(img).astype(np.int16)
    if a.shape[:2] != (DH, DW):
        return None
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    gray = ((r * 77 + g * 150 + b * 29) >> 8).astype(np.uint8)
    red_rel = ((r > 50) & (r > g * 112 // 100 + 6) & (r > b * 112 // 100 + 6))
    box = aug.find_red_box(red_rel)
    if box is None:
        return None
    g32 = aug.bilinear_c(gray, *box)
    v = g32.astype(np.float32).reshape(-1)
    mean = v.mean()
    sd = ((v - mean) ** 2).mean() ** 0.5
    if sd < 1.0:
        sd = 1.0
    q = np.clip(((v - mean) / sd * SCALE_F).astype(np.int8), -127, 127)
    return q.reshape(SZ, SZ)


def load_real_features(folder):
    """读取目录下所有 png，返回 (特征列表, 文件数, 因无红框丢弃数)"""
    feats = []
    nfile = 0
    ndrop = 0
    if not os.path.isdir(folder):
        return feats, 0, 0
    for fn in sorted(os.listdir(folder)):
        if not fn.lower().endswith(".png"):
            continue
        nfile += 1
        try:
            img = Image.open(os.path.join(folder, fn)).convert("RGB")
        except Exception:
            ndrop += 1
            continue
        q = real_feature(img)
        if q is None:
            ndrop += 1
        else:
            feats.append(q)
    return feats, nfile, ndrop


def synth_features(cls, n, rng, nrng):
    """合成增强样本补足（复用 augment_train 的同款管线）"""
    base = aug.load_sign(cls)
    out = []
    tries = 0
    while len(out) < n and tries < n * 30:
        tries += 1
        q = aug.extract_feature(aug.make_image(base, rng, nrng))
        if q is not None:
            out.append(q)
    if len(out) < n:
        raise RuntimeError("class %d synth only %d/%d" % (cls, len(out), n))
    return out


def main():
    samples_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "real_samples")
    out_header = sys.argv[2] if len(sys.argv) > 2 else os.path.join(SKETCH, "sign_templates.h")
    out_report = os.path.join(HERE, "train_real_report.txt")

    rng = random.Random(aug.SEED + 777)
    nrng = np.random.default_rng(aug.SEED + 777)

    train = [[] for _ in range(8)]
    test = []          # test[cls] = [(feat, is_real), ...]
    stats = []

    for cls in range(1, 9):
        real, nfile, ndrop = load_real_features(os.path.join(samples_dir, str(cls)))
        n_real = len(real)
        row = [cls, nfile, n_real, ndrop, 0, 0]   # cls, files, usable, dropped, real_in_train, synth_in_train

        if n_real >= MIN_REAL:
            random.Random(aug.SEED + cls * 31).shuffle(real)
            n_test = max(2, n_real // 5)
            test.append([(q, True) for q in real[:n_test]])
            train[cls - 1] = real[n_test:]
            row[4] = len(train[cls - 1])
            need = N_TPL - row[4]
            if need > 0:
                train[cls - 1] += synth_features(cls, need, rng, nrng)
                row[5] = need
        else:
            # 真实样本太少：全部用合成，避免把噪声当模板
            all_s = synth_features(cls, aug.N_TOTAL, rng, nrng)
            random.Random(aug.SEED + cls * 31).shuffle(all_s)
            train[cls - 1] = all_s[:N_TPL]
            test.append([(q, False) for q in all_s[N_TPL:]])
            row[5] = N_TPL
        stats.append(row)
        print("class %d: files=%d usable=%d dropped=%d -> train real=%d synth=%d" %
              (cls, nfile, n_real, ndrop, row[4], row[5]))

    for c in range(8):
        if len(train[c]) != N_TPL:
            raise RuntimeError("class %d template count %d != %d" % (c + 1, len(train[c]), N_TPL))

    # ---------------- 留出验证 ----------------
    lines = []
    lines.append("真实样本训练报告（生成时间种子 %d）" % (aug.SEED + 777))
    lines.append("样本目录: %s" % samples_dir)
    lines.append("特征提取与固件同款：80x60 RGB -> gray/redRel -> 红框 -> 双线性32x32 -> 归一化int8")
    lines.append("")
    lines.append("类别  采集文件  可用  丢弃  入库真实  入库合成")
    for row in stats:
        lines.append("  %d      %3d      %3d    %3d       %3d        %3d" % tuple(row))
    lines.append("")

    real_ok = real_total = 0
    synth_ok = synth_total = 0
    conf = [[0] * 8 for _ in range(8)]
    for cls in range(8):
        nok_r = nok_s = 0
        for q, is_real in test[cls]:
            sc = [max(aug.ncc(q, t) for t in train[c]) for c in range(8)]
            pred = int(np.argmax(sc))
            conf[cls][pred] += 1
            if is_real:
                real_total += 1
                if pred == cls:
                    real_ok += 1
                    nok_r += 1
            else:
                synth_total += 1
                if pred == cls:
                    synth_ok += 1
                    nok_s += 1
        nr = sum(1 for _, r in test[cls] if r)
        ns = len(test[cls]) - nr
        lines.append("class %d: real %d/%d  synth %d/%d" %
                     (cls + 1, nok_r, nr, nok_s, ns))
    lines.append("")
    if real_total:
        lines.append("REAL 留出准确率: %d/%d = %.1f%%" %
                     (real_ok, real_total, 100.0 * real_ok / real_total))
    if synth_total:
        lines.append("SYNTH 留出准确率: %d/%d = %.1f%%" %
                     (synth_ok, synth_total, 100.0 * synth_ok / synth_total))
    lines.append("")
    lines.append("混淆矩阵 (行=真实, 列=预测):")
    lines.append("     " + " ".join("%4d" % (j + 1) for j in range(8)))
    for i in range(8):
        lines.append("  %d " % (i + 1) + " ".join("%4d" % v for v in conf[i]))
    report = "\n".join(lines) + "\n"
    open(out_report, "w", encoding="utf-8").write(report)
    print("\n" + report)

    # ---------------- 备份旧库并写新库 ----------------
    if os.path.exists(out_header):
        backup = out_header[:-2] + "_synth_backup.h"
        shutil.copy2(out_header, backup)
        print("BACKUP -> %s" % backup)

    h = []
    h.append("/* 自动生成，勿手工编辑 —— 由 tools/train_real.py 生成 */")
    h.append("/* 标志识别特征库：8 类 x %d 模板（真实样本优先，不足用合成补足） */" % N_TPL)
    h.append("/* 特征提取与固件同款：80x60 -> 相对红框 -> 双线性32x32 -> 归一化int8 */")
    h.append("#ifndef SIGN_TEMPLATES_H")
    h.append("#define SIGN_TEMPLATES_H")
    h.append("#include <stdint.h>")
    h.append("#define SR_CLASS_COUNT     8")
    h.append("#define SR_TPL_PER_CLASS   %d" % N_TPL)
    h.append("#define SR_FEAT_SIZE      %d" % (SZ * SZ))
    h.append("#define SR_SCALE_F        %d" % SCALE_F)
    h.append("/* 每个值 = 归一化灰度 int8 + 128；库中读取时减 128 还原 */")
    h.append("static const uint8_t SR_TEMPLATES_U8[SR_CLASS_COUNT][SR_TPL_PER_CLASS][SR_FEAT_SIZE] = {")
    for cls in range(8):
        h.append("  { /* class %d */" % (cls + 1))
        for k in range(N_TPL):
            h.append("    {")
            vals = (train[cls][k].astype(np.int16) + 128).reshape(-1).tolist()
            for s in range(0, SZ * SZ, 16):
                h.append("      " + ",".join(str(v) for v in vals[s:s + 16]) + ",")
            h.append("    },")
        h.append("  },")
    h.append("};")
    h.append("#endif /* SIGN_TEMPLATES_H */")
    os.makedirs(os.path.dirname(os.path.abspath(out_header)), exist_ok=True)
    open(out_header, "w", encoding="utf-8").write("\n".join(h) + "\n")
    print("WROTE %s (%d bytes)" % (out_header, os.path.getsize(out_header)))
    print("WROTE %s" % out_report)
    print("\n下一步：Arduino IDE 重新编译烧录；先敲 c 清空现场模板，再用 v 看 LIB scores。")


if __name__ == "__main__":
    main()
