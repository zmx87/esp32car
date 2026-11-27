#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固件本地I2C轮询reg01写RAM; 本脚本ST-Link非侵入读RAM(不halt).
只在reg01变化时打印一行人话: 哪几个格子亮.
RAM布局: [0]=A5 [1]=loop; 读法k: [2+3k]=cur [3+3k]=hist_or [4+3k]=hist_and
reg01 = k=3 -> [11]=cur [12]=or [13]=and
"""
import time
from datetime import datetime
from pyocd.core.helpers import ConnectHelper

RAM = 0x20004F00

def lit_cells(v):
    """返回亮起的格子编号列表: bit0=第1格 ... bit7=第8格"""
    return [i + 1 for i in range(8) if (v >> i) & 1]

with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as s:
    t = s.target
    t.resume()   # 连接默认halt, 必须显式恢复让固件本地I2C持续轮询
    print("=== 4路循迹 reg01 人话监视器 ===")
    print("挡黑纸时, 哪几个格子亮就会打印出来.")
    print("请按固定节奏: 第1探头挡3秒->松开2秒 -> 第2探头挡3秒->松开2秒 -> ...")
    print("每个探头挡的时候, 让黑纸紧贴探头正下方.")
    print("自动停止: 40秒")
    print("=" * 50)
    prev = None
    t0 = time.time()
    while (time.time() - t0) < 40:
        d = t.read_memory_block8(RAM, 14)
        if d[0] != 0xA5:
            print("固件未就绪")
            break
        cur = d[11]
        if cur != prev:
            ts = datetime.now().strftime("%H:%M:%S")
            cells = lit_cells(cur)
            if cells:
                msg = "亮起的格: " + " ".join("第%d格" % c for c in cells)
            else:
                msg = "全部熄灭(黑纸离开)"
            print("[%s] reg01=%s  %s" % (ts, format(cur, "08b"), msg))
            prev = cur
        time.sleep(0.15)
    print("=" * 50)
    print("done")
