#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
4路循迹 I2C 扫描监视器
------------------------------------------------
自动扫描所有 COM 口，找到正在输出 "4CH TRACK I2C SCAN" 的那个，
把扫到的 I2C 地址和 4 路 bit 读数列出来，并解释哪种读法有效。

用法：
    python i2c_scan_monitor.py            # 自动扫描
    python i2c_scan_monitor.py COM5       # 指定端口

注意：
  1. 这是读 STM32 板 PA9(TX) 的诊断串口，不是 ESP32-CAM 的 COM9。
  2. USB-TTL 只接 3 根：TXD->PA10, RXD->PA9, GND->GND。VCC 不要接。
  3. 固件每 3 秒重复扫描一次，随时打开都能看到完整结果。
  4. Ctrl+C 退出。
"""
import sys
import time
import serial
import serial.tools.list_ports

MAGIC = b"4CH TRACK I2C SCAN"


def list_ports():
    return [p.device for p in serial.tools.list_ports.comports()]


def try_port(port):
    try:
        s = serial.Serial(port=port, baudrate=115200, bytesize=8,
                          parity='N', stopbits=1, timeout=0.2)
    except Exception:
        return False
    buf = bytearray()
    end = time.time() + 4.0
    got = False
    try:
        while time.time() < end:
            data = s.read(256)
            if data:
                buf.extend(data)
                if MAGIC in bytes(buf):
                    got = True
                    return True
            time.sleep(0.02)
    finally:
        s.close()
    return got


def auto_detect():
    ports = list_ports()
    if not ports:
        return None
    print("[扫描] 发现端口: %s" % ", ".join(ports))
    for p in ports:
        print("[扫描] 试 %s ..." % p, end=" ")
        if try_port(p):
            print("命中 ✓")
            return p
        print("无数据/非本固件")
    return None


def main():
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        port = auto_detect()
    if not port:
        print()
        print("[错误] 没找到输出 I2C SCAN 的端口。检查清单：")
        print("  1) USB-TTL 的 TXD -> STM32 PA10, RXD -> PA9, GND -> GND")
        print("  2) VCC 千万别接")
        print("  3) 烧的是 4路循迹I2C扫描诊断版_20261127.hex")
        print("  4) 按一下 STM32 复位键")
        print("  5) 关掉占用串口的其它助手/Arduino 监视器/采集脚本")
        return 1

    try:
        ser = serial.Serial(port=port, baudrate=115200, bytesize=8,
                            parity='N', stopbits=1, timeout=0.2)
    except Exception as e:
        print("[错误] 打不开 %s: %s" % (port, e))
        return 1

    print()
    print("=" * 70)
    print(" 已打开 %s @ 115200 —— 4路循迹 I2C 扫描诊断" % port)
    print(" 每 3 秒自动重扫一次。请记录 FOUND addr 和下面三种读法的结果")
    print(" Ctrl+C 退出")
    print("=" * 70)

    buf = bytearray()
    try:
        while True:
            data = ser.read(256)
            if data:
                buf.extend(data)
                text = bytes(buf).decode("ascii", errors="replace")
                while "\n" in text:
                    line, _, text = text.partition("\n")
                    line = line.strip()
                    if not line:
                        continue
                    if line.startswith("===") or line.startswith("PB10"):
                        print("\n" + line)
                    elif "FOUND" in line:
                        print("  >>> " + line + "   <<< 记住这个地址")
                    elif "pure-read" in line or "reg" in line:
                        print("      " + line)
                    else:
                        print("  " + line)
                buf = bytearray(text.encode("ascii", errors="replace"))
                if len(buf) > 8192:
                    buf.clear()
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n已退出。")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
