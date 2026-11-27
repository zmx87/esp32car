#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
循迹 ADC 诊断串口监视器
------------------------------------------------
自动扫描所有 COM 口，找到正在输出 "L=xxxx M=xxxx R=xxxx" 的那个，
把三路原始 ADC 值显示出来，并给出黑/白/绿参考判断。

用法：
    python track_adc_monitor.py            # 自动扫描
    python track_adc_monitor.py COM5       # 指定端口
    python track_adc_monitor.py COM5 115200

注意：
  1. 这是读 STM32 板 PA9(TX)/PA10(RX) 的诊断串口，不是 ESP32-CAM 的 COM9。
  2. USB-TTL 只要接 3 根线：TXD/RXD/GND，VCC 不要接。
  3. 运行前关闭占用该串口的其它串口助手/Arduino 监视器。
  4. 若一直扫不到：检查接线、确认烧的是 ADC 诊断版 Project.hex、按一下复位。
"""
import sys
import time
import re
import serial
import serial.tools.list_ports

LINE_RE = re.compile(rb"L\s*=\s*(\d+)\s+M\s*=\s*(\d+)\s+R\s*=\s*(\d+)")


def list_ports():
    return [p.device for p in serial.tools.list_ports.comports()]


def try_port(port):
    """打开端口听 2.5 秒，返回是否收到 L= 行"""
    try:
        s = serial.Serial(port=port, baudrate=115200, bytesize=8,
                          parity='N', stopbits=1, timeout=0.2)
    except Exception:
        return False
    buf = bytearray()
    end = time.time() + 2.5
    got = False
    try:
        while time.time() < end:
            data = s.read(256)
            if data:
                buf.extend(data)
                if LINE_RE.search(bytes(buf)):
                    got = True
                    break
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
        print("无数据")
    return None


def classify(v):
    if v < 100:
        return "很低(接近0V)"
    if v > 3900:
        return "很高(接近3.3V)"
    return ""


def main():
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        port = auto_detect()
    if not port:
        print()
        print("[错误] 没找到输出 L= 的端口。检查清单：")
        print("  1) USB-TTL 的 TXD 接 STM32 的 PA10，RXD 接 PA9，GND 接 GND")
        print("  2) VCC 千万别接")
        print("  3) 烧的是 ADC 诊断版 Project.hex（TRACK_DIAG_MODE=2）")
        print("  4) 按一下 STM32 复位键")
        print("  5) 若 COM9 被 ESP32-CAM 占用，别用它")
        return 1

    try:
        ser = serial.Serial(port=port, baudrate=115200, bytesize=8,
                            parity='N', stopbits=1, timeout=0.2)
    except Exception as e:
        print("[错误] 打不开 %s: %s" % (port, e))
        return 1

    print()
    print("=" * 68)
    print(" 已打开 %s @ 115200 —— 循迹 ADC 诊断" % port)
    print(" 用白纸分别挡住 左/中/右 探头，看对应那一路数值是否明显跳变")
    print(" 记录：黑底 = ?   白线 = ?   绿色场地 = ?")
    print(" Ctrl+C 退出")
    print("=" * 68)

    buf = bytearray()
    count = 0
    try:
        while True:
            data = ser.read(256)
            if data:
                buf.extend(data)
                for m in LINE_RE.finditer(bytes(buf)):
                    l, mm, r = (int(x) for x in m.groups())
                    count += 1
                    print("[%03d] L=%-5d %-14s M=%-5d %-14s R=%-5d %s"
                          % (count, l, classify(l), mm, classify(mm), r, classify(r)))
                # 只保留最后一行不完整的部分
                last = bytes(buf).rfind(b"\n")
                if last >= 0:
                    del buf[:last + 1]
                if len(buf) > 4096:
                    buf.clear()
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n已退出。")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
