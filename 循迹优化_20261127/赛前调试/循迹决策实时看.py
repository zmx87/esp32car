#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实时读固件循迹决策缓冲(0x20004F00)，显示 哪格黑->err->舵机->左右轮。
用于架空状态下用黑纸挡探头，肉眼确认转向方向对不对。不halt芯片，不干扰运行。"""
import time
from pyocd.core.helpers import ConnectHelper

BASE = 0x20004F00

def describe(raw):
    """raw位: 1=黑(挡住), 0=白(反光). 从左到右 bit0..bit3"""
    black = [str(i+1) for i in range(4) if (raw >> i) & 1]
    if not black:
        return "4格全白(反光)"
    return "第%s格黑" % "、".join(black)

with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as ses:
    t = ses.target
    t.resume(); time.sleep(0.3)
    print("=" * 60)
    print("循迹决策实时监视 — 40秒后自动停止")
    print("架空车，用黑纸在探头下方5~15mm处挡住，看下面输出：")
    print("  挡第1格(最左) -> 舵机应>90(左转) 才对（去追左边的白线）")
    print("  挡第4格(最右) -> 舵机应<90(右转) 才对")
    print("=" * 60)
    last_raw = None
    for k in range(400):
        t.resume()
        d = t.read_memory_block8(BASE, 100)
        if d[0] != 0xA5:
            time.sleep(0.05); continue
        b = 4 + 6 * (d[1] % 16)
        raw = d[b]
        nw  = d[b+1]
        err = d[b+2] - 128
        servo = d[b+3]
        L = d[b+4] - 128
        R = d[b+5] - 128
        # 只在raw变化时打印，减少刷屏
        if raw != last_raw:
            if nw == 4:
                turn = "路口直行"
            elif nw == 0:
                turn = "全黑丢线-停车"
            elif servo > 90:
                turn = "左转"
            elif servo < 90:
                turn = "右转"
            else:
                turn = "直行"
            print("[%3d] raw=%s %-14s err=%+d 舵机=%d° 左=%+d 右=%+d -> %s"
                  % (k, format(raw, '04b'), describe(raw), err, servo, L, R, turn))
            last_raw = raw
        time.sleep(0.05)
    t.resume()
    print("已停止")
