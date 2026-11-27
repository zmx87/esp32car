#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-CAM 视觉帧监视器（带命令诊断）
------------------------------------------------
以 HEX 读取 UART 帧 AA 55 id conf checksum，锁定帧头、校验、翻译标志名；
同时可敲命令看 ESP32 内部识别状态，定位"识别不到"的原因。

交互命令（在窗口里直接输入后回车）：
    v   看当前摄像头画面：红框 + 特征图 + 识别库8类分数(LIB scores) + 判定（识别不对先敲它）
    s   看现场标定模板：像官方几号 + 颜色特征图
    1..8    当场抓帧存为标志 1..8 的现场模板（存完告诉你像几号，防存错）
    l   列出已保存模板编号，并标出存错槽位的
    p   查看识别状态  SIG:有无标志  RAW:候选id  CONF:置信度
    x   强制按当前画面分类并回一帧
    c   清空所有模板（含识别库的现场模板）
    h   帮助
    Ctrl+C 退出

注意：w1..w8 实拍样本采集请双击 D:/car/赛前调试/真实样本采集_双击运行.bat，
       不要在本窗口手动敲 w（会输出 9600 字节二进制数据刷屏）。

识别已封装为独立库：8类 x 32张多维度增强模板（距离/平移/倾斜/亮度/色彩/噪声/模糊）。
v 输出里 LIB -> id score=.. 是库的主判定，LIB scores 列出8类各自 NCC 分数。

标志编号（以官方规则为准，别记反）：
    1停止  2直行  3左转  4右转  5人行横道  6注意儿童  7禁止右转  8禁止左转

用法：
    python esp32_frame_monitor.py                 # 默认 COM9 115200
    python esp32_frame_monitor.py COM3 115200     # 指定端口/波特率

注意：运行前先关闭占用该串口的串口助手/Arduino 串口监视器。
"""
import sys
import time
import threading
import serial

SIGN_NAME = {
    0: "无标志",
    1: "停止",
    2: "直行",
    3: "左转",
    4: "右转",
    5: "人行横道(鸣笛)",
    6: "注意儿童(减速)",
    7: "禁止右转",
    8: "禁止左转",
}

CMD_HELP = "命令: v=看画面(LIB库8类分数)  s=看模板  1..8=存模板  l=列模板  p=状态  x=强制分类  c=清空  h=帮助\n实拍采集请用 D:/car/赛前调试/真实样本采集_双击运行.bat（勿在此窗口敲 w1..w8）\n编号: 1停止 2直行 3左转 4右转 5人行 6儿童 7禁止右转 8禁止左转"


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
    try:
        baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    except ValueError:
        baud = 115200

    try:
        ser = serial.Serial(port=port, baudrate=baud, bytesize=8,
                            parity='N', stopbits=1, timeout=0.2)
    except Exception as e:
        print("[错误] 无法打开 %s：%s" % (port, e))
        print("处理：1) 关闭串口助手/Arduino 串口监视器  2) 确认设备管理器里的端口名  3) 检查 USB-TTL 接线")
        return 1

    print("已打开 %s @ %d 8N1" % (port, baud))
    print("等待帧……（上电初期的 ROM 启动日志会自动忽略）")
    print(CMD_HELP)
    print("-" * 72)

    state = 0            # 0=找 0xAA, 1=已见 0xAA 等 0x55, 2=收剩余 3 字节
    frame = bytearray()
    frames = 0
    bad = 0
    t0 = time.time()
    last_report = t0
    window_start = t0
    window_frames = 0
    last_print = {}
    PRINT_GAP = 0.10
    textbuf = bytearray()   # 收集非帧的可打印文本（命令响应）

    # 后台键盘线程：输入命令发给 ESP32
    stop = threading.Event()

    def key_thread():
        while not stop.is_set():
            try:
                line = sys.stdin.readline()
            except Exception:
                return
            if not line:
                return
            cmd = line.strip()
            if cmd:
                try:
                    ser.write((cmd + "\n").encode("ascii", "ignore"))
                    print(">>> 已发送命令: %s" % cmd)
                except Exception as e:
                    print("[发送失败] %s" % e)
    t = threading.Thread(target=key_thread, daemon=True)
    t.start()

    def flush_text():
        """把缓冲区里的可打印文本按行打印出来"""
        nonlocal textbuf
        while b"\n" in textbuf:
            line, _, rest = bytes(textbuf).partition(b"\n")
            textbuf = bytearray(rest)
            s = line.decode("ascii", "ignore").strip()
            if s:
                print("  | %s" % s)

    try:
        while True:
            data = ser.read(64)
            if not data:
                now = time.time()
                if now - last_report >= 2.0 and frames == 0:
                    print("[提示] %d s 内未收到完整帧，检查 TX 是否接到 USB-TTL 的 RX、是否共地" %
                          int(now - t0))
                    last_report = now
                continue

            for b in data:
                if state == 0:
                    if b == 0xAA:
                        frame = bytearray([0xAA])
                        state = 1
                    else:
                        # 非帧字节：收集可打印文本（命令响应）
                        if b in (10, 13) or 32 <= b < 127:
                            textbuf.append(b)
                            if b == 10:
                                flush_text()
                elif state == 1:
                    if b == 0x55:
                        frame.append(0x55)
                        state = 2
                    elif b == 0xAA:
                        frame = bytearray([0xAA])
                    else:
                        state = 0
                        if 32 <= b < 127:
                            textbuf.append(b)
                elif state == 2:
                    frame.append(b)
                    if len(frame) == 5:
                        frames += 1
                        window_frames += 1
                        sid, conf, chk = frame[2], frame[3], frame[4]
                        expect = (0xAA + 0x55 + sid + conf) & 0xFF
                        ok = (chk == expect)
                        if not ok:
                            bad += 1
                        name = SIGN_NAME.get(sid, "未知(%d)" % sid)
                        flag = "OK " if ok else "BAD"
                        now = time.time()

                        if now - window_start >= 1.0:
                            rate = window_frames / (now - window_start)
                            print("[%7.3fs] >>> 实际帧率 %.1f 帧/秒 (预期约 10)" % (now - t0, rate))
                            window_start = now
                            window_frames = 0

                        key = (sid, conf)
                        if key not in last_print or now - last_print[key] >= PRINT_GAP:
                            last_print[key] = now
                            print("[%7.3fs] %s  AA 55 %02X %02X %02X   id=%d %-14s conf=%3d  校验=%s" %
                                  (now - t0, flag, sid, conf, chk, sid, name, conf, flag))
                        state = 0
                        frame = bytearray()
    except KeyboardInterrupt:
        stop.set()
        dur = time.time() - t0
        print("-" * 72)
        print("统计：%.1f 秒内收到 %d 帧，校验失败 %d 帧，平均 %.1f 帧/秒" %
              (dur, frames, bad, frames / dur if dur > 0 else 0))
    finally:
        stop.set()
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
