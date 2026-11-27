#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""同时用多种I2C读法读0x78，实时显示。用户挡黑探头时看哪种读法的值变化。
通过ST-Link模拟I2C，halt芯片。"""
import time
from pyocd.core.helpers import ConnectHelper

GPIOB = 0x40010C00
CRH, IDR, ODR = 0x04, 0x08, 0x0C
ADDR = 0x78

def mode(t, pin, m):
    a = GPIOB + CRH; sh = (pin - 8) * 4
    v = t.read_memory_block32(a, 1)[0] & ~(0xF << sh) | (m << sh)
    t.write_memory_block32(a, [v])

def odr(t, pin, v):
    a = GPIOB + ODR; c = t.read_memory_block32(a, 1)[0]
    c = (c | (1 << pin)) if v else (c & ~(1 << pin))
    t.write_memory_block32(a, [c])

def idr(t, pin):
    return (t.read_memory_block32(GPIOB + IDR, 1)[0] >> pin) & 1

class I2C:
    def __init__(self, t, scl=10, sda=11): self.t=t; self.scl=scl; self.sda=sda
    def d(self): time.sleep(0.00005)
    def sdo(self): mode(self.t, self.sda, 7)
    def sdi(self): mode(self.t, self.sda, 4)
    def sc_h(self): odr(self.t, self.scl, 1)
    def sc_l(self): odr(self.t, self.scl, 0)
    def sd_h(self): odr(self.t, self.sda, 1)
    def sd_l(self): odr(self.t, self.sda, 0)
    def start(self):
        self.sdo(); self.sd_h(); self.sc_h(); self.d(); self.sd_l(); self.d(); self.sc_l(); self.d()
    def stop(self):
        self.sdo(); self.sd_l(); self.sc_l(); self.d(); self.sc_h(); self.d(); self.sd_h(); self.d()
    def wr(self, b):
        self.sdo()
        for i in range(8):
            self.sd_h() if (b & 0x80) else self.sd_l()
            self.d(); self.sc_h(); self.d(); self.sc_l(); self.d(); b = (b << 1) & 0xFF
        self.sd_h(); self.sdi(); self.d(); self.sc_h(); self.d()
        ack = idr(self.t, self.sda); self.sc_l(); self.d(); self.sdo()
        return ack
    def rd(self, ack):
        self.sdi(); b = 0
        for i in range(8):
            self.sc_h(); self.d(); b = (b << 1) | idr(self.t, self.sda); self.sc_l(); self.d()
        self.sdo(); self.sd_h() if ack else self.sd_l()
        self.d(); self.sc_h(); self.d(); self.sc_l(); self.d(); self.sd_h()
        return b

def m_pure(i):  # 纯读
    i.start(); a = i.wr((ADDR<<1)|1); v = i.rd(1) if a==0 else None; i.stop(); return v

def m_wrrd(i):  # 写地址后RepeatedStart读, 不写寄存器
    i.start(); i.wr(ADDR<<1); i.start(); a = i.wr((ADDR<<1)|1); v = i.rd(1) if a==0 else None; i.stop(); return v

def m_reg(i, reg, n=1):  # 寄存器读
    i.start(); a1 = i.wr(ADDR<<1)
    if a1: i.stop(); return None
    i.wr(reg)
    i.start(); a2 = i.wr((ADDR<<1)|1)
    if a2: i.stop(); return None
    vs = [i.rd(1 if k<n-1 else 0) for k in range(n)]
    i.stop(); return vs[0] if n==1 else vs

def b8(v): return format(v,"08b") if v is not None else "-----"

with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as s:
    t = s.target; t.halt()
    i = I2C(t)
    mode(t, 10, 7); mode(t, 11, 7); odr(t, 10, 1); odr(t, 11, 1)
    time.sleep(0.02)
    print("=== 多读法实时对比 (每0.4秒刷新, 25秒后自动停) ===")
    print("拿黑纸依次挡4个探头, 看哪一列出现 ! 变化标记")
    print("pure=纯读 wrrd=写地址后读 reg00/reg01/reg05=寄存器读")
    print("")
    seen = {k: set() for k in ("pure","wrrd","reg00","reg01","reg05")}
    prev = {}
    t0 = time.time()
    try:
        while (time.time() - t0) < 25:
            vals = {
                "pure": m_pure(i),
                "wrrd": m_wrrd(i),
                "reg00": m_reg(i, 0x00),
                "reg01": m_reg(i, 0x01),
                "reg05": m_reg(i, 0x05),
            }
            marks = []
            for k, v in vals.items():
                if isinstance(v, int):
                    seen[k].add(v)
                    if k in prev and prev[k] != v:
                        marks.append(k+"!")
                    prev[k] = v
            line = "  ".join("%s:%s" % (k, b8(v)) for k, v in vals.items())
            if marks: line += "   <== " + ",".join(marks)
            print(line)
            time.sleep(0.4)
    except KeyboardInterrupt:
        pass
    print("\n=== 汇总: 每种读法出现过的所有值 ===")
    for k in ("pure","wrrd","reg00","reg01","reg05"):
        vals_seen = [b8(v) for v in sorted(seen[k])]
        print("  %-6s : %s%s" % (k, "  ".join(vals_seen), "   <== 有变化!" if len(seen[k])>1 else ""))
    print("done")
