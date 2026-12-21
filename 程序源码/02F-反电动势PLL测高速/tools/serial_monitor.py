# -*- coding: utf-8 -*-
"""
平衡车串口监视器（绕开正点原子串口助手）

用途：
  1) 自动找到 CH340(VID:PID=1A86:7523)，按指定波特率打开
  2) 前若干字节按十六进制打印，用来判断"没数据"还是"波特率不对出来的乱码"
  3) 之后按行解析 CSV 帧（CurL,ActL），实时打印并统计帧率

用法：
  python serial_monitor.py                 # 默认 9600（蓝牙模块默认值），COM 自动选
  python serial_monitor.py -b 460800       # 换波特率
  python serial_monitor.py -p COM3         # 指定端口
  python serial_monitor.py -t 5            # 只跑 5 秒
  python serial_monitor.py -s "[joystick,0,-100,0,0]"   # 2 秒后下发摇杆包

注意：同一个 COM 口不能被两个程序同时打开。运行前请先关掉串口助手。
"""

import argparse
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("缺少 pyserial，请先执行: python -m pip install pyserial")


CH340_VID_PID = [(0x1A86, 0x7523), (0x1A86, 0x55D4)]


def pick_port(user_port):
    """挑 CH340 那个口；找不到就列出全部候选让人工指定。"""
    ports = list(list_ports.comports())
    if not ports:
        sys.exit("没有发现任何串口设备。检查 USB 线是否插好、CH340 驱动是否安装。")

    if user_port:
        for p in ports:
            if p.device.upper() == user_port.upper():
                return p.device
        sys.exit("指定的 %s 不存在。当前可用: %s"
                 % (user_port, ", ".join(p.device for p in ports)))

    for p in ports:
        if (p.vid, p.pid) in CH340_VID_PID:
            return p.device

    print("没找到 CH340，当前串口列表：")
    for p in ports:
        print("  %-6s %s  [%04X:%04X]" % (p.device, p.description, p.vid or 0, p.pid or 0))
    sys.exit("请用 -p 指定端口，例如: python serial_monitor.py -p COM3")


def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("-p", "--port", default=None, help="串口号，如 COM3；缺省自动找 CH340")
    ap.add_argument("-b", "--baud", type=int, default=9600, help="波特率，默认 9600")
    ap.add_argument("-t", "--time", type=float, default=0, help="运行秒数，0 表示一直跑到 Ctrl+C")
    ap.add_argument("-s", "--send", default=None, help="启动 2 秒后下发的文本，如 \"300,300\"")
    ap.add_argument("-n", "--hexdump", type=int, default=64, help="开头按十六进制打印的字节数")
    args = ap.parse_args()

    port = pick_port(args.port)

    try:
        ser = serial.Serial(port, args.baud, bytesize=8, parity="N",
                            stopbits=1, timeout=0.05, xonxoff=False, rtscts=False)
    except serial.SerialException as e:
        sys.exit("打开 %s 失败: %s\n  多半是被别的程序占用了（串口助手没关），先关掉再试。" % (port, e))

    print("已打开 %s @ %d 8N1    开始抓取，Ctrl+C 结束" % (port, args.baud))

    buf = bytearray()
    hex_left = args.hexdump          # 还剩多少字节要打十六进制
    lines = 0
    bad = 0
    t0 = time.time()
    t_send = t0 + 2.0
    sent = False
    last_report = t0

    try:
        while True:
            now = time.time()
            if args.time and now - t0 >= args.time:
                break
            if args.send is not None and not sent and now >= t_send:
                ser.write(args.send.encode("ascii"))
                ser.flush()
                print(">>> 已下发: %r" % args.send)
                sent = True

            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                if now - last_report >= 1.0:
                    if len(buf) == 0 and lines == 0:
                        print("……%.0f 秒内 0 字节：PA9 没在发 / 线没接 / 固件没烧进去"
                              % (now - t0))
                    last_report = now
                continue

            if hex_left > 0:
                show = chunk[:hex_left]
                hex_left -= len(show)
                print("HEX %-3s %s" % (len(show),
                      " ".join("%02X" % c for c in show)))
                if hex_left == 0:
                    print("（以上为开头原始字节；若是 42 4F 4F 54 说明链路完全正常）")

            buf.extend(chunk)

            # 按行/按包解析：']' 也当包尾（BlueSerial 的 [plot,x,y] 没有换行）
            while True:
                idx = -1
                cut = 0
                for sep in (b"\r\n", b"\n", b"]"):
                    k = buf.find(sep)
                    if k >= 0 and (idx < 0 or k < idx):
                        idx = k
                        cut = k + len(sep)
                if idx < 0:
                    break
                raw = bytes(buf[:idx]).decode("ascii", "replace").strip()
                del buf[:cut]
                if "[" in raw:
                    raw = raw[raw.find("[") + 1:].strip()
                if not raw:
                    continue
                lines += 1
                print("[%7.3f] %s" % (time.time() - t0, raw))

            if now - last_report >= 1.0:
                rate = lines / (now - t0) if now > t0 else 0
                print("    --- 累计 %d 行，平均 %.1f 帧/s ---" % (lines, rate))
                last_report = now

    except KeyboardInterrupt:
        pass
    except serial.SerialException as e:
        print("串口读取出错（线被拔了？）: %s" % e)
    finally:
        ser.close()

    dt = time.time() - t0
    print("\n=== 汇总 ===")
    print("端口 %s @ %d，运行 %.1f 秒" % (port, args.baud, dt))
    print("收到 %d 行，平均 %.1f 帧/s" % (lines, lines / dt if dt > 0 else 0))
    if lines == 0:
        print("0 行数据，按顺序查：")
        print("  1. 固件是否真的烧进去（Keil Rebuild + Download，改过 .c 要选 Reload）")
        print("  2. CH340 与板子是否共地（GND 必须接）")
        print("  3. PA9 是否接 CH340 的 RXD（不是 TXD）")
        print("  4. 波特率是否 460800，且无流控")


if __name__ == "__main__":
    main()
