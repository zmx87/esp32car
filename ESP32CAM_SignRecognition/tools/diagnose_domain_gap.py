#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
路径一致性诊断（2026-11-24 修复后版本）
=========================================
早期的本脚本自带一套旧特征提取实现，会给出"训练/推理 NCC=-0.38"的历史数据，
那正是实机识别率低的根因（已修复）。现在改为直接复用 augment_train.py 的同款
extract_feature，并读回生成的 sign_templates.h，验证：
  1) 库中模板能被同款特征正确匹配（跨种子留出准确率）
  2) 若将来谁改动了固件采样而忘了同步训练脚本，可在本脚本加"固件路径"实现复查

用法：python diagnose_domain_gap.py
"""
import importlib.util, os, random, re
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('at', os.path.join(HERE, 'augment_train.py'))
at = importlib.util.module_from_spec(spec)
spec.loader.exec_module(at)

def load_lib():
    h = open(at.OUT_HEADER, encoding='utf-8').read()
    blocks = re.findall(r'\{ /\* class (\d) \*/(.*?)\n  \},', h, re.S)
    lib = {}
    for cid, body in blocks:
        tpls = []
        for m in re.finditer(r'\{([^{}]+)\}', body):
            vals = [int(x) - 128 for x in re.findall(r'\d+', m.group(1))]
            if len(vals) == at.SZ * at.SZ:
                tpls.append(np.array(vals, dtype=np.int8).reshape(at.SZ, at.SZ))
        lib[int(cid)] = tpls
    return lib

def main():
    lib = load_lib()
    print("库: 类数=%d 每类模板数=%s" % (len(lib), {len(v) for v in lib.values()}))
    bases = [at.load_sign(i) for i in range(1, 9)]

    for seed in (SEED_A := 999, 20261125, 12345):
        rng = random.Random(seed); nrng = np.random.default_rng(seed)
        correct = total = conf78 = 0
        matrix = np.zeros((8, 8), int)
        for c in range(1, 9):
            for _ in range(12):
                q = at.extract_feature(at.make_image(bases[c - 1], rng, nrng))
                if q is None:
                    continue
                sc = {cc: max(at.ncc(q, t) for t in lib[cc]) for cc in range(1, 9)}
                pred = max(sc, key=sc.get)
                correct += (pred == c); total += 1
                matrix[c - 1, pred - 1] += 1
                if (c == 7 and pred == 8) or (c == 8 and pred == 7):
                    conf78 += 1
        print("\n种子 %d: %d/%d = %.1f%%  7<->8混淆=%d" %
              (seed, correct, total, 100.0 * correct / max(1, total), conf78))
        print("     " + " ".join("%4d" % (j + 1) for j in range(8)))
        for i in range(8):
            print("  %d " % (i + 1) + " ".join("%4d" % v for v in matrix[i]))

if __name__ == '__main__':
    main()
