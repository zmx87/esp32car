#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""精确探测 0x78 模块的读法：纯读 / 寄存器0x00 / 寄存器0x05，各读10次。
通过 ST-Link 模拟 I2C，不需要串口线。"""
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

def read_pure(i):
    i.start(); a = i.wr((ADDR << 1) | 1)
    v = i.rd(1) if a == 0 else None
    i.stop()
    return a, v

def read_reg(i, reg):
    i.start(); a1 = i.wr(ADDR << 1)
    if a1 != 0: i.stop(); return a1, None
    i.wr(reg)
    i.start(); a2 = i.wr((ADDR << 1) | 1)
    v = i.rd(1) if a2 == 0 else None
    i.stop()
    return a2, v

with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as s:
    t = s.target; t.halt()
    i = I2C(t)
    mode(t, 10, 7); mode(t, 11, 7); odr(t, 10, 1); odr(t, 11, 1)
    time.sleep(0.02)
    print("=== pure read x10 ===")
    vals = []
    for n in range(10):
        a, v = read_pure(i); vals.append(v)
        print("  #%d ack=%d val=%s bin=%s" % (n, a, ("%02X"%v) if v is not None else "None",
              format(v,"08b") if v is not None else "-"))
        time.sleep(0.05)
    print("=== reg 0x00 x10 ===")
    for n in range(10):
        a, v = read_reg(i, 0x00)
        print("  #%d ack=%d val=%s bin=%s" % (n, a, ("%02X"%v) if v is not None else "None",
              format(v,"08b") if v is not None else "-"))
        time.sleep(0.05)
    print("=== reg 0x05 x10 ===")
    for n in range(10):
        a, v = read_reg(i, 0x05)
        print("  #%d ack=%d val=%s bin=%s" % (n, a, ("%02X"%v) if v is not None else "None",
              format(v,"08b") if v is not None else "-"))
        time.sleep(0.05)
