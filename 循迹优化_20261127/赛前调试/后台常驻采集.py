#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""常驻后台：连续 resume 采样循迹决策，每0.1秒把最新帧写入 决策实时.txt。
解决的问题：pyocd 采集进程一退出就会让芯片停在暂停态，导致用户摆纸时程序没跑。
本脚本持续持有调试会话并不断 resume，芯片始终运行。"""
import time
from pyocd.core.helpers import ConnectHelper

BASE = 0x20004F00
OUTF = r"D:\car\赛前调试\决策实时.txt"

def desc(raw):
    b = [str(i+1) for i in range(4) if (raw >> i) & 1]
    return ("第%s格黑" % "、".join(b)) if b else "4格全反光(白)"

with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as ses:
    t = ses.target
    t.reset(); time.sleep(0.5)
    t.resume()
    with open(OUTF, "w", encoding="utf-8") as f:
        f.write("启动 %s\n" % time.strftime("%H:%M:%S"))
    while True:
        try:
            t.resume()
            d = t.read_memory_block8(BASE, 100)
            if d[0] == 0xA5:
                b = 4 + 6 * (d[1] % 16)
                raw = d[b]; nw = d[b+1]; err = d[b+2]-128
                servo = d[b+3]; L = d[b+4]-128; R = d[b+5]-128
                turn = "左转" if servo > 90 else ("右转" if servo < 90 else "直行/停")
                line = "cnt=%d %s raw=%s %-16s err=%+d 舵机=%d 左=%+d 右=%+d %s" % (
                    d[2], time.strftime("%H:%M:%S"), format(raw, "04b"),
                    desc(raw), err, servo, L, R, turn)
                with open(OUTF, "w", encoding="utf-8") as f:
                    f.write(line + "\n")
        except Exception as e:
            with open(OUTF, "a", encoding="utf-8") as f:
                f.write("ERR %s\n" % e)
        time.sleep(0.1)
