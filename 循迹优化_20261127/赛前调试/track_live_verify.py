#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""循迹诊断（记录回放版）：静默采样 40 秒，结束后一次性打印汇总，不用追着屏幕看。

RAM 0x20004F00 环形缓冲: [0]=A5 [1]=写指针 [2]=次数 [3]=状态
[4+6*i]=raw, nwhite, error+128, 舵机角, 左轮+128, 右轮+128
"""
import time
from collections import defaultdict
from pyocd.core.helpers import ConnectHelper

RAM = 0x20004F00
N = 16
DURATION = 40          # 采样时长（秒）


def lit_cells(raw):
    return [i + 1 for i in range(4) if (raw >> i) & 1]


def desc(raw):
    cells = lit_cells(raw)
    if not cells:
        return "4格全压白"
    if len(cells) == 4:
        return "4格全黑底(丢线)"
    return "黑格:" + ",".join("第%d格" % c for c in cells)


with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as s:
    t = s.target
    t.resume()   # 连接默认 halt，必须恢复固件运行
    print("=" * 72)
    print("循迹诊断 - 静默记录版（40秒）")
    print("现在开始操作：挡第1格3秒→松开→挡第4格3秒→松开（可重复）")
    print("期间屏幕基本不动，40秒后自动打印汇总，不用追屏幕。")
    print("=" * 72, flush=True)

    samples = []
    last_cnt = -1
    t0 = time.time()
    last_tick = -1
    while (time.time() - t0) < DURATION:
        d = t.read_memory_block8(RAM, 4 + 6 * N)
        if d[0] == 0xA5:
            cnt = d[2]
            if cnt != last_cnt:
                last_cnt = cnt
                wp = d[1] % N
                b = 4 + 6 * wp
                samples.append((
                    cnt, d[3], d[b], d[b + 1], d[b + 2] - 128,
                    d[b + 3], d[b + 4] - 128, d[b + 5] - 128,
                ))
        elapsed = int(time.time() - t0)
        if elapsed != last_tick and elapsed % 5 == 0:
            print("  已记录 %d 秒 (%d 帧)..." % (elapsed, len(samples)), flush=True)
            last_tick = elapsed
        time.sleep(0.04)

    print("=" * 72)
    print("===== 汇总：每种探头组合对应的转向 =====")
    print("(程序约定：舵机>90=左转, <90=右转；左轮快=右转, 右轮快=左转)")
    groups = defaultdict(list)
    for row in samples:
        groups[row[2]].append(row)
    for raw in sorted(groups):
        rows = groups[raw]
        errs = [r[4] for r in rows]
        servos = [r[5] for r in rows]
        lefts = [r[6] for r in rows]
        rights = [r[7] for r in rows]
        print("raw=%s  %-22s 帧数=%3d  err=%+d..%+d  舵机=%d..%d°  左轮=%+d..%+d  右轮=%+d..%+d"
              % (format(raw, "04b"), desc(raw), len(rows),
                 min(errs), max(errs), min(servos), max(servos),
                 min(lefts), max(lefts), min(rights), max(rights)))

    print()
    print("===== 最后 24 次状态变化（带时间） =====")
    for r in samples[-24:]:
        print("#%d st=%d raw=%s %-20s err=%+d 舵机=%d° 左/右=%+d/%+d"
              % (r[0], r[1], format(r[2], "04b"), desc(r[2]), r[4], r[5], r[6], r[7]))
    print("=" * 72)
    print("完成。请把「汇总」整段贴回来。")
