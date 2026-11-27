#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测 0x78 模块各种读法，找哪个返回随探头变化的字节。仅测 0x78/0x3C，快速。"""
import time
from pyocd.core.helpers import ConnectHelper

GPIOB = 0x40010C00
CRH, IDR, ODR = 0x04, 0x08, 0x0C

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
    def d(self): time.sleep(0.00002)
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

def bin8(v): return format(v, "08b")

with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as s:
    t = s.target; t.halt()
    i = I2C(t)
    mode(t, 10, 7); mode(t, 11, 7); odr(t, 10, 1); odr(t, 11, 1)
    time.sleep(0.02)

    ADDR = 0x78
    print("=== A) 直接读地址(纯读), addr=0x78 ===")
    i.start(); a = i.wr((ADDR << 1) | 1); v = i.rd(1) if a == 0 else None; i.stop()
    print("  ack=%d val=%s" % (a, bin8(v) if v is not None else "-"))

    print("=== B) 写地址后RepeatedStart读(不写寄存器), addr=0x78 ===")
    i.start(); a1 = i.wr(ADDR << 1)
    i.start(); a2 = i.wr((ADDR << 1) | 1); v = i.rd(1) if a2 == 0 else None; i.stop()
    print("  a1=%d a2=%d val=%s" % (a1, a2, bin8(v) if v is not None else "-"))

    print("=== C) 寄存器读 reg00~0x0F (非FF的列出) ===")
    for reg in range(0x10):
        i.start(); a1 = i.wr(ADDR << 1)
        if a1: i.stop(); continue
        i.wr(reg)
        i.start(); a2 = i.wr((ADDR << 1) | 1)
        v = i.rd(1) if a2 == 0 else None
        i.stop()
        if v is not None and v != 0xFF:
            print("  reg=0x%02X a2=%d val=%02X bin=%s" % (reg, a2, v, bin8(v)))

    print("=== D) 连读4字节(纯读多字节) ===")
    i.start(); a = i.wr((ADDR << 1) | 1)
    if a == 0:
        vs = [i.rd(1 if k < 3 else 0) for k in range(4)]
        i.stop()
        print("  ack=%d vals=%s" % (a, [hex(x) for x in vs]))
    else:
        i.stop(); print("  NACK")

    print("=== E) addr=0x3C 直接读 ===")
    i.start(); a = i.wr((0x3C << 1) | 1); v = i.rd(1) if a == 0 else None; i.stop()
    print("  ack=%d val=%s" % (a, bin8(v) if v is not None else "-"))
    print("done")
