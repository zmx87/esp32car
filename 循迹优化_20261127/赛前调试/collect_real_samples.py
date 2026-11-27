#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
真实样本连拍采集（ESP32-CAM）====================================================
配合固件 w1..w8 命令使用。★默认每类采完停下来，按回车才进下一类（从容换牌）★。

类采完后提示三选一：回车=进入下一类；m 或 m10=当前类再追加 10 张；q=结束。
每张间隔约 1.2 秒，期间请缓慢改变角度/距离/高低/光照。
加 --auto 可切回全自动（一次回车跑完 1..8，类间 15 秒换牌倒计时）。

★标签不需要手工打：脚本发的是 w几，存进去就是几号。
  图片保存到本目录下 real_samples/<id>/001.png ...（80x60 RGB）
★到比赛现场也用这个流程采现场图标。

用法：
    python collect_real_samples.py COM9 24                    # 默认：全 8 类各 24 张，逐类回车切换
    python collect_real_samples.py COM9 24 7,8                 # 应急：只补采某几类
    python collect_real_samples.py COM9 24 "" 15 --auto        # 全自动：一次回车跑完，类间 15 秒
    python collect_real_samples.py COM9 24 "" 15 --single      # 逐张按回车确认

参数：端口 / 每类张数 / 类别列表（逗号分隔，默认 1..8）/ 换牌倒计时秒数（仅 --auto 用）/ --auto / --single
"""
import os
import sys
import time

try:
    import serial
except ImportError:
    print("缺少 pyserial，请先执行: python -m pip install pyserial")
    sys.exit(1)

from PIL import Image

try:
    import msvcrt                      # Windows：倒计时期间检测回车/q
except ImportError:
    msvcrt = None

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, "real_samples")
DW, DH = 80, 60
PAYLOAD = DW * DH * 2          # 80*60 个 uint16 = 9600 字节
NAMES = {
    1: "停止", 2: "直行", 3: "左转", 4: "右转",
    5: "人行横道", 6: "儿童", 7: "禁止右转(斜杠从左上到右下)",
    8: "禁止左转(斜杠从右上到左下)",
}


def rgb565_to_image(data):
    """ESP32 发来的 uint16 为小端序，按 OV2640 RGB565 位域还原成 RGB"""
    if len(data) != PAYLOAD:
        raise ValueError("payload length %d != %d" % (len(data), PAYLOAD))
    img = Image.new("RGB", (DW, DH))
    px = img.load()
    for y in range(DH):
        row = y * DW
        for x in range(DW):
            off = (row + x) * 2
            v = data[off] | (data[off + 1] << 8)
            r = ((v >> 11) & 0x1F) * 8
            g = ((v >> 5) & 0x3F) * 4
            b = (v & 0x1F) * 8
            px[x, y] = (r, g, b)
    return img


def read_text_line(ser, timeout):
    """读一行 ASCII 文本，跳过空行；超时返回 ''"""
    ser.timeout = timeout
    end = time.time() + timeout
    while time.time() < end:
        line = ser.readline()
        if not line:
            continue
        s = line.decode("ascii", "ignore").strip()
        if s:
            return s
    return ""


def capture_one(ser, cls, timeout=8.0):
    """发 w<cls>，收一张图。返回 ((img, box), err)

    固件发完 CAP_START 文本后紧跟 9600 字节二进制图像，其中必然含 0x0A/0x0D，
    因此全程按字节流解析 + 单一硬截止，任何情况最多等 timeout 秒，绝不静默卡死。
    """
    ser.timeout = 0.05
    ser.reset_input_buffer()
    ser.write(("w%d\n" % cls).encode("ascii"))
    ser.flush()
    t0 = time.time()
    stream = b""

    def fill(need):
        nonlocal stream
        end = time.time() + timeout
        while len(stream) < need and time.time() < end:
            n = ser.in_waiting
            chunk = ser.read(n if n > 0 else 1)
            if chunk:
                stream += chunk
            else:
                time.sleep(0.005)
            if time.time() - t0 > timeout:
                break

    # 1) 在字节流里找 "CAP_START <cls> ... \n"，不用 readline
    marker = ("CAP_START %d " % cls).encode("ascii")
    header = None
    while time.time() - t0 < timeout:
        i = stream.find(marker)
        if i >= 0:
            j = stream.find(b"\n", i)
            if j >= 0:
                header = stream[i:j].decode("ascii", "ignore")
                stream = stream[j + 1:]
                break
        fill(len(stream) + 128)
    if header is None:
        return None, ("等待 CAP_START 超时，串口收到=%r" % stream[:100])

    if "CAP_ERR" in header:
        return None, header

    parts = header.split()
    if len(parts) < 6:
        return None, "CAP_START 格式错误: %s" % header
    try:
        box = tuple(int(v) for v in parts[2:6])
    except ValueError:
        return None, "CAP_START 坐标错误: %s" % header

    # 2) 严格读满 9600 字节，不按换行切分
    while len(stream) < PAYLOAD and time.time() - t0 < timeout:
        fill(PAYLOAD)
    if len(stream) < PAYLOAD:
        return None, ("图像数据超时，只收到 %d/%d 字节" % (len(stream), PAYLOAD))
    data = stream[:PAYLOAD]
    stream = stream[PAYLOAD:]

    # 3) CAP_END 只作确认，最多再等 1 秒
    tend = time.time() + 1.0
    while b"CAP_END" not in stream and time.time() < tend:
        fill(len(stream) + 32)

    try:
        return (rgb565_to_image(data), box), ""
    except ValueError as e:
        return None, str(e)


def countdown(seconds, nxt):
    """换牌倒计时：回车=立即开始，q=退出。返回 True 继续 / False 退出"""
    if seconds <= 0:
        return True
    if msvcrt is None:
        print("  %d 秒后自动开始 %d 号..." % (seconds, nxt), flush=True)
        time.sleep(seconds)
        return True
    end = time.time() + seconds
    last = -1
    while True:
        left = max(0, int(end - time.time()))
        if left != last:
            print("\r  >>> %d 秒后开始采集 %d 号（摆好牌！回车=立即开始 / q=退出）... " % (left, nxt),
                  end="", flush=True)
            last = left
        if msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\r", "\n"):
                print()
                return True
            if ch.lower() == "q":
                print()
                return False
        if time.time() >= end:
            print()
            return True
        time.sleep(0.15)


def banner(cls, existing, tag="开始"):
    print("\n" + "#" * 64)
    print("### %s采集：%d 号  %s （该号已存 %d 张）" % (tag, cls, NAMES[cls], existing))
    if tag == "开始":
        print("### 请把【%d 号 %s】摆到摄像头前，让红框框住标志" % (cls, NAMES[cls]))
    print("#" * 64, flush=True)


def collect_class(ser, cls, count, single):
    """采完一类，返回 (本次新增张数, 该号累计张数)。q 跳过返回 (0, existing)。"""
    folder = os.path.join(OUT_DIR, str(cls))
    os.makedirs(folder, exist_ok=True)
    existing = len([f for f in os.listdir(folder) if f.lower().endswith(".png")])
    banner(cls, existing)

    ok = 0
    for i in range(count):
        print("  [%d/%d] 采集中..." % (i + 1, count), end="", flush=True)
        result, err = None, ""
        for attempt in range(1, 4):
            result, err = capture_one(ser, cls)
            if not err:
                break
            if attempt < 3:
                print(" 失败(%s)，重试%d/2..." % (err, attempt), end="", flush=True)
                time.sleep(0.5)
        if err:
            print(" [失败] %s" % err)
            continue
        img, box = result
        fn = os.path.join(folder, "%03d.png" % (existing + ok + 1))
        img.save(fn)
        ok += 1
        print(" [OK] %s  box=%s" % (os.path.basename(fn), box))
        if single and i < count - 1:
            input("  按回车采下一张...")
        elif i < count - 1:
            time.sleep(1.2)
    print("\n  ★ %d 号 %s 采集完成：本次新增 %d 张，该号累计 %d 张" %
          (cls, NAMES[cls], ok, existing + ok), flush=True)
    return ok, existing + ok


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    auto = "--auto" in sys.argv          # 默认手动：每类采完按回车才进下一类
    single = "--single" in sys.argv
    port = args[0] if len(args) > 0 else "COM9"
    count = int(args[1]) if len(args) > 1 else 24
    if len(args) > 2 and args[2].strip():
        classes = [int(v) for v in args[2].split(",") if 1 <= int(v) <= 8]
    else:
        classes = list(range(1, 9))
    gap = int(args[3]) if len(args) > 3 else 15

    os.makedirs(OUT_DIR, exist_ok=True)
    print("=" * 64)
    print("真实样本连拍采集  port=%s  每类=%d 张  类别=%s" %
          (port, count, ",".join(str(c) for c in classes)))
    if auto:
        print("模式=自动（一次回车跑完 1→8，类间 %d 秒换牌）  逐张=%s" %
              (gap, "是" if single else "否"))
    else:
        print("模式=手动（每类采完按回车才进下一类，可输入 m 追加）  逐张=%s" %
              ("是" if single else "否"))
    print("保存目录: %s" % OUT_DIR)
    print("编号: " + "  ".join("%d=%s" % (i, NAMES[i]) for i in classes))
    print("=" * 64)
    if auto:
        print("★ 只按一次回车，脚本自动从 1 号跑到 %d 号，类间 %d 秒换牌。" % (classes[-1], gap))
        print("★ 倒计时时摆好下一块牌，按回车可立即开始，q 跳过。\n")
        input("准备好后按回车开始全自动采集: ")
    else:
        print("★ 每类采完会停下来，你从容换牌后再按回车进下一类。")
        print("★ 采完想给当前类多采几张：输入 m（再采 %d 张）或 m10（再采 10 张）。" % count)
        print("★ 输入 q 结束；中途随时 Ctrl+C 退出。\n")
        input("摆好 %d 号牌后按回车开始采集: " % classes[0])

    ser = serial.Serial(port, 115200, timeout=1)
    time.sleep(0.3)
    ser.reset_input_buffer()

    total_ok = 0
    try:
        for idx, cls in enumerate(classes):
            if idx > 0 and auto:
                print("\n" + "=" * 64)
                print("### 上一类完成！现在请换成 【%d 号 %s】 的标志牌" % (cls, NAMES[cls]))
                print("=" * 64)
                if not countdown(gap, cls):
                    print("用户退出。")
                    return
            ok, _ = collect_class(ser, cls, count, single=single)
            total_ok += ok

            # 手动模式：本类采完停下来，从容换牌；可给当前类追加样本，或结束
            if not auto and idx < len(classes) - 1:
                nxt = classes[idx + 1]
                while True:
                    print("\n" + "=" * 64)
                    print("### %d 号 %s 已采完，下一类是 【%d 号 %s】" %
                          (cls, NAMES[cls], nxt, NAMES[nxt]))
                    print("### 请从容换牌：回车=开始 %d 号   m=当前类追加   q=结束" % nxt)
                    print("=" * 64)
                    ans = input(">>> 回车 / m 或 m10 / q : ").strip().lower()
                    if ans == "":
                        break
                    if ans == "q":
                        print("提前结束，共新增 %d 张。" % total_ok)
                        return
                    if ans == "m" or (ans.startswith("m") and ans[1:].isdigit()):
                        extra = int(ans[1:]) if ans[1:].isdigit() else count
                        if extra <= 0:
                            print("  张数必须大于 0，重新输入。")
                            continue
                        ok2, _ = collect_class(ser, cls, extra, single=single)
                        total_ok += ok2
                        continue
                    print("  未识别，请输入：回车 / m / m10 / q")
        print("\n" + "=" * 64)
        print("全部完成！共新增 %d 张。样本在 %s" % (total_ok, OUT_DIR))
        print("下一步：双击同目录下的 训练真实样本_双击运行.bat")
        print("=" * 64)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
