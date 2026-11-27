#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""引导式验证循迹转向方向：屏幕提示挡哪格，自动读固件决策，最后直接给结论。"""
import time
from pyocd.core.helpers import ConnectHelper

BASE = 0x20004F00

def sample(t, seconds):
    """采集一段时间内的 (raw, servo, L, R)，返回出现最多的那一组。"""
    from collections import Counter
    c = Counter()
    t0 = time.time()
    while time.time() - t0 < seconds:
        t.resume()
        d = t.read_memory_block8(BASE, 100)
        if d[0] == 0xA5:
            b = 4 + 6 * (d[1] % 16)
            key = (d[b], d[b+3], d[b+4]-128, d[b+5]-128)
            c[key] += 1
        time.sleep(0.04)
    if not c:
        return (None, None, None, None)
    return c.most_common(1)[0][0]

def cnt(t):
    return t.read_memory_block8(BASE, 4)[2]

def main():
    with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as ses:
        t = ses.target
        t.resume(); time.sleep(0.4)
        print("=" * 62)
        print("循迹方向一键判定 — 全程约 20 秒，请跟着提示操作")
        print("判据：车沿白线走，白线在哪边就往哪边转")
        print("     舵机 >90 = 左转， <90 = 右转")
        print("=" * 62)

        input("按回车开始：先把4个探头的黑纸全部拿开（全反光）...")
        a = sample(t, 3)
        print("  -> 全反光采样: raw=%04b 舵机=%s°" % (a[0], a[1]))

        input("按回车：用黑纸只挡【第1格 = 车头最左边那个探头】，保持3秒...")
        b = sample(t, 3)
        print("  -> 挡第1格采样: raw=%04b 舵机=%s° 左=%s 右=%s" % (b[0], b[1], b[2], b[3]))

        input("按回车：换成只挡【第4格 = 车头最右边那个探头】，保持3秒...")
        c = sample(t, 3)
        print("  -> 挡第4格采样: raw=%04b 舵机=%s° 左=%s 右=%s" % (c[0], c[1], c[2], c[3]))

        t.resume()
        print("=" * 62)
        print("判定结果：")
        ok = True
        if b[0] is not None and bin(b[0]).count('1') == 1 and (b[0] & 0x01):
            if b[1] is not None and b[1] < 90:
                print("  [对] 挡第1格(白线在右) -> 右转 %s° ✓" % b[1])
            else:
                print("  [错] 挡第1格(白线在右) -> 舵机%s° 应<90右转" % b[1]); ok = False
        else:
            print("  [?] 挡第1格采样 raw=%s 不像只挡了第1格，请重测" % (format(b[0], '04b') if b[0] is not None else 'None')); ok = False
        if c[0] is not None and bin(c[0]).count('1') == 1 and (c[0] & 0x08):
            if c[1] is not None and c[1] > 90:
                print("  [对] 挡第4格(白线在左) -> 左转 %s° ✓" % c[1])
            else:
                print("  [错] 挡第4格(白线在左) -> 舵机%s° 应>90左转" % c[1]); ok = False
        else:
            print("  [?] 挡第4格采样 raw=%s 不像只挡了第4格，请重测" % (format(c[0], '04b') if c[0] is not None else 'None')); ok = False
        print("-" * 62)
        if ok:
            print("  >>> 方向正确！当前固件可直接上赛道。")
        else:
            print("  >>> 方向反了：把 config.h 的 TRACK_ERROR_INVERT 改成 1，重编译烧录。")
        print("=" * 62)

if __name__ == "__main__":
    main()
