#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证 C 风格双线性采样与训练侧 PIL BILINEAR 是否一致（NCC 应接近 1.0）。"""
import numpy as np
from PIL import Image

SZ = 32

def bilinear_c(gray, bx, by, bw, bh, GW, GH):
    """模拟将写入固件的 C 双线性：center-aligned，边界 clamp，结果截断 uint8"""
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
                    cx = max(0, min(GW - 1, bx + x0 + dx))
                    cy = max(0, min(GH - 1, by + y0 + dy))
                    acc += float(gray[cy, cx]) * wx * wy
            out[sy, sx] = acc
    return np.clip(out, 0, 255).astype(np.uint8)

def pil_bilinear(gray, bx, by, bw, bh):
    crop = Image.fromarray(gray.astype(np.uint8)).crop((bx, by, bx + bw, by + bh))
    return np.array(crop.resize((SZ, SZ), Image.BILINEAR), dtype=np.uint8)

def ncc_u8(a, b):
    a = a.astype(np.float32); b = b.astype(np.float32)
    a = (a - a.mean()) / (a.std() + 1e-6)
    b = (b - b.mean()) / (b.std() + 1e-6)
    return float((a * b).mean())

rng = np.random.default_rng(1)
sims = []
for t in range(20):
    GW, GH = 80, 60
    gray = rng.integers(0, 256, (GH, GW), dtype=np.uint8)
    bw, bh = int(rng.integers(20, 60)), int(rng.integers(20, 50))
    bx, by = int(rng.integers(0, GW - bw)), int(rng.integers(0, GH - bh))
    a = bilinear_c(gray, bx, by, bw, bh, GW, GH)
    b = pil_bilinear(gray, bx, by, bw, bh)
    sims.append(ncc_u8(a, b))
print("C双线性 vs PIL双线性 NCC: 平均 %.4f 最低 %.4f 最高 %.4f" %
      (np.mean(sims), np.min(sims), np.max(sims)))
print("像素完全一致比例: %.3f" % np.mean([
    np.mean(bilinear_c(rng.integers(0,256,(60,80),dtype=np.uint8),5,5,40,40,80,60) ==
            pil_bilinear(rng.integers(0,256,(60,80),dtype=np.uint8),5,5,40,40,80,60))]))
