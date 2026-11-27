#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通过 ST-Link 直接操纵 STM32 GPIO 模拟 I2C，探测 4 路循迹模块接在哪两个脚、什么线序。
不需要串口线、不需要重新烧录。"""
import time
import sys

try:
    from pyocd.core.helpers import ConnectHelper
    from pyocd.target.pack import cmsis_pack
except Exception as e:
    print("pyocd import failed:", e)
    sys.exit(1)

GPIOA_BASE = 0x40010800
GPIOB_BASE = 0x40010C00
GPIOC_BASE = 0x40011000
CRL = 0x00
CRH = 0x04
IDR = 0x08
ODR = 0x0C

def pin_shift(pin):
    return (pin - 8) * 4 if pin >= 8 else pin * 4

def set_mode(tgt, port, pin, mode):
    """mode: 7=开漏输出50MHz, 4=浮空输入, 8=上拉输入"""
    base = port
    off = CRH if pin >= 8 else CRL
    sh = pin_shift(pin)
    addr = base + off
    cur = tgt.read_memory_block32(addr, 1)[0]
    cur &= ~(0xF << sh)
    cur |= (mode << sh)
    tgt.write_memory_block32(addr, [cur])

def set_odr(tgt, port, pin, val):
    addr = port + ODR
    cur = tgt.read_memory_block32(addr, 1)[0]
    if val: cur |= (1 << pin)
    else:   cur &= ~(1 << pin)
    tgt.write_memory_block32(addr, [cur])

def read_idr(tgt, port, pin):
    return (tgt.read_memory_block32(port + IDR, 1)[0] >> pin) & 1

class SoftI2C:
    def __init__(self, tgt, port, scl, sda):
        self.t = tgt; self.port = port; self.scl = scl; self.sda = sda
    def delay(self): time.sleep(0.00005)
    def sda_out(self): set_mode(self.t, self.port, self.sda, 7)
    def sda_in(self):  set_mode(self.t, self.port, self.sda, 4)
    def scl_h(self): set_odr(self.t, self.port, self.scl, 1)
    def scl_l(self): set_odr(self.t, self.port, self.scl, 0)
    def sda_h(self): set_odr(self.t, self.port, self.sda, 1)
    def sda_l(self): set_odr(self.t, self.port, self.sda, 0)
    def start(self):
        self.sda_out(); self.sda_h(); self.scl_h(); self.delay()
        self.sda_l(); self.delay(); self.scl_l(); self.delay()
    def stop(self):
        self.sda_out(); self.sda_l(); self.scl_l(); self.delay()
        self.scl_h(); self.delay(); self.sda_h(); self.delay()
    def wr_byte(self, d):
        self.sda_out()
        for i in range(8):
            self.sda_h() if (d & 0x80) else self.sda_l()
            self.delay(); self.scl_h(); self.delay(); self.scl_l(); self.delay()
            d = (d << 1) & 0xFF
        self.sda_h(); self.sda_in(); self.delay()
        self.scl_h(); self.delay()
        ack = read_idr(self.t, self.port, self.sda)
        self.scl_l(); self.delay(); self.sda_out()
        return ack
    def rd_byte(self, ack):
        self.sda_in(); d = 0
        for i in range(8):
            self.scl_h(); self.delay()
            d = (d << 1) | read_idr(self.t, self.port, self.sda)
            self.scl_l(); self.delay()
        self.sda_out()
        self.sda_h() if ack else self.sda_l()
        self.delay(); self.scl_h(); self.delay(); self.scl_l(); self.delay()
        self.sda_h()
        return d

def scan(tgt, port, scl, sda, label):
    i2c = SoftI2C(tgt, port, scl, sda)
    set_mode(tgt, port, scl, 7); set_mode(tgt, port, sda, 7)
    set_odr(tgt, port, scl, 1); set_odr(tgt, port, sda, 1)
    time.sleep(0.01)
    found = []
    for addr in range(1, 128):
        # 写方向探测
        i2c.start(); ack_w = i2c.wr_byte(addr << 1); i2c.stop()
        # 读方向探测
        i2c.start(); ack_r = i2c.wr_byte((addr << 1) | 1)
        val = None
        if ack_r == 0:
            val = i2c.rd_byte(1)
        i2c.stop()
        if ack_w == 0 or ack_r == 0:
            found.append((addr, ack_w, ack_r, val))
    print("[%s] found=%d %s" % (label, len(found),
          " ".join("0x%02X(w%d,r%d,v%s)" % (a, w, r, ("%02X"%v) if v is not None else "-")
                   for a, w, r, v in found[:10])))
    return found

def main():
    with ConnectHelper.session_with_chosen_probe(target_override="stm32f103c8") as session:
        tgt = session.target
        tgt.halt()
        print("=== Probe all GPIO pairs for I2C device ===")
        # 先试 PB10/PB11 两种线序
        scan(tgt, GPIOB_BASE, 10, 11, "PB10=SCL PB11=SDA")
        scan(tgt, GPIOB_BASE, 11, 10, "PB11=SCL PB10=SDA")
        # PA 口常见组合（PA0~PA7）
        scan(tgt, GPIOA_BASE, 0, 1, "PA0=SCL PA1=SDA")
        scan(tgt, GPIOA_BASE, 1, 0, "PA1=SCL PA0=SDA")
        scan(tgt, GPIOA_BASE, 4, 5, "PA4=SCL PA5=SDA")
        scan(tgt, GPIOA_BASE, 5, 4, "PA5=SCL PA4=SDA")
        scan(tgt, GPIOA_BASE, 6, 7, "PA6=SCL PA7=SDA")
        scan(tgt, GPIOA_BASE, 7, 6, "PA7=SCL PA6=SDA")
        print("=== done ===")

if __name__ == "__main__":
    main()
