#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通过 ST-Link 实时读 STM32 RAM 里的 4 路循迹状态字节。
不需要串口线。增强：记录每个 bit 历史出现过的值，避免错过瞬间弹回。"""
import time
from pyocd.core.helpers import ConnectHelper

RAM = 0x20004F00

def main():
    with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as s:
        t = s.target
        print("=== 4CH Track Live Read (ST-Link RAM) ===")
        print("用【黑色】物体紧贴某个探头(5mm内)，逐个测试，看哪个 bit 翻转")
        print("（白纸对浅色桌面可能无变化；黑底白线地图里黑色=底、白色=线）")
        print("格式: raw=0xXX b7..b0  HIST=每个位历史出现过的值(*=变化过)")
        print("Ctrl+C 退出\n")
        seen = [set() for _ in range(8)]
        last_report = time.time()
        try:
            while True:
                d = t.read_memory_block8(RAM, 12)
                if d[0] != 0xA5:
                    print("magic=0x%02X (固件未运行读数诊断版?)" % d[0])
                else:
                    cnt = d[1]
                    v = d[2]
                    bits = d[3:11]
                    bstr = "".join(str(x) for x in reversed(bits))  # b7..b0
                    changed = False
                    for i, b in enumerate(bits):
                        if b not in seen[i]:
                            seen[i].add(b)
                            changed = True
                    flag = "  <== CHANGED" if changed else ""
                    print("raw=0x%02X b7..b0=%s cnt=%d%s" % (v, bstr, cnt, flag))
                    if time.time() - last_report >= 3.0:
                        last_report = time.time()
                        parts = []
                        for i in range(8):
                            vals = "".join(str(x) for x in sorted(seen[i]))
                            mark = "*" if len(seen[i]) > 1 else " "
                            parts.append("b%d=%s%s" % (i, vals, mark))
                        print("   HIST(b0..b7): " + "  ".join(parts))
                time.sleep(0.4)
        except KeyboardInterrupt:
            print("\n已退出。")

if __name__ == "__main__":
    main()
