# -*- coding: utf-8 -*-
"""
02F 示波帧蓝牙监视器（编码器测速 vs 无感测速）

用途：
  通过蓝牙串口（或 USB-TTL）读取 02F 发来的示波帧，实时画曲线，
  点“录制”后把两轮的无感转速与编码器转速逐帧比较，结束时给出：
    最大相对误差 / 平均相对误差 / 相对误差均方根；
  录制完成后可点“导出”，把录制窗口内的平均转速与左右轮/综合的三项误差
  另存为 xlsx（文件名可自定，默认带时间戳）。
  相对误差定义： e = (无感 − 有感) / |有感| × 100%
  编码器读数 = 0 的样本无法定义相对误差，直接剔除并计数；平均转速按有效样本统计。

支持两种帧格式（自动识别列数）：
  4 列：[plot,左Enc,左Sen,右Enc,右Sen]
  8 列：[plot,左Enc,左Hf,左Pll,左Sen,右Enc,右Hf,右Pll,右Sen]

用法：
  1) 先在 Windows 设置 → 蓝牙和其他设备 里配对蓝牙模块（HC-05/HC-06 常用 PIN 1234），
     模块上电后系统会出现 "Standard Serial over Bluetooth link (COMx)"；
  2) 运行脚本，未连接时每 1.5 s 自动刷新串口列表并优先选中蓝牙口（也可手动“刷新”/下拉选择）；
  3) 点“连接”，连接成功后“录制”“暂停”按钮才可用；录制中途蓝牙断开会自动结束录制并保留已录结果。

  python bt_scope_monitor.py                  # 打开界面
  python bt_scope_monitor.py -p COM5          # 预选串口
  python bt_scope_monitor.py -b 9600          # 波特率（默认 9600）
  python bt_scope_monitor.py --demo           # 无硬件演示：模拟示波帧

依赖：Python 3 自带 tkinter；真实串口需要 pyserial（pip install pyserial）。
注意：同一个 COM 口不能被两个程序同时打开，运行前先关掉串口助手。
"""

from __future__ import annotations

import argparse
import math
import queue
import random
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass

try:
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
except Exception as exc:  # pragma: no cover
    sys.exit("无法导入 tkinter：%s\n请使用完整安装的 Python（带 Tcl/Tk）。" % exc)

try:
    import serial
    from serial.tools import list_ports
    SERIAL_OK = True
except Exception:  # 缺少 pyserial 时仍可启动界面 / 演示模式
    serial = None
    list_ports = None
    SERIAL_OK = False

try:
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
    XLSX_OK = True
except Exception:  # 缺少 openpyxl 时界面照常，导出时提示安装
    Workbook = None
    Alignment = Border = Font = PatternFill = Side = None
    XLSX_OK = False


# ----------------------------------------------------------------------------
# 配色与字体（白色背景、简约风格）
# ----------------------------------------------------------------------------
BG = "#FFFFFF"
TEXT = "#111827"
MUTED = "#6B7280"
FAINT = "#9CA3AF"
BORDER = "#E5E7EB"
GRID = "#EEF0F3"
ACCENT = "#2563EB"
ACCENT_SOFT = "#EFF6FF"
ENC_COLOR = "#6B7280"      # 有感（编码器）
SEN_COLOR = "#2563EB"      # 无感（两段式 Sen）
DANGER = "#DC2626"
OK_COLOR = "#059669"

FONT = "Microsoft YaHei UI"
MONO = "Consolas"


def font(size, weight="normal", mono=False):
    # 负数字号 = 像素高度，保证 125%/150% 缩放的 Windows 上界面比例不变
    return (MONO if mono else FONT, -max(8, int(round(size * 1.33))), weight)


def _enable_dpi_awareness():
    """Windows 高分屏下按物理像素绘制，避免整窗被系统放大后超出屏幕。"""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass


_enable_dpi_awareness()


# ----------------------------------------------------------------------------
# 帧解析
# ----------------------------------------------------------------------------
@dataclass(frozen=True)
class Frame:
    enc_l: int
    sen_l: int
    enc_r: int
    sen_r: int


def parse_payload(payload: str):
    """解析方括号内部文本，如 'plot,0123,0118,0121,0115'。失败返回 None。"""
    parts = [p.strip() for p in payload.split(",")]
    if len(parts) < 2 or parts[0].lower() != "plot":
        return None
    try:
        vals = [int(p) for p in parts[1:]]
    except ValueError:
        return None
    if len(vals) == 4:
        # [plot, 左Enc, 左Sen, 右Enc, 右Sen]
        return Frame(vals[0], vals[1], vals[2], vals[3])
    if len(vals) == 8:
        # [plot, 左Enc, 左Hf, 左Pll, 左Sen, 右Enc, 右Hf, 右Pll, 右Sen]
        return Frame(vals[0], vals[3], vals[4], vals[7])
    return None


class FrameDecoder:
    """按 '[' 和 ']' 切帧；串口开头的 BOOT 文本、行尾换行都自动跳过。"""

    MAX_BUF = 4096

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, chunk: bytes):
        self.buf.extend(chunk)
        if len(self.buf) > self.MAX_BUF:
            self.buf = bytearray(self.buf[-512:])
        out = []
        while True:
            s = self.buf.find(b"[")
            if s < 0:
                self.buf.clear()
                break
            e = self.buf.find(b"]", s + 1)
            if e < 0:
                if s > 0:
                    del self.buf[:s]
                if len(self.buf) > 256:
                    self.buf = bytearray(self.buf[-64:])
                break
            raw = bytes(self.buf[s + 1:e]).decode("ascii", "ignore")
            del self.buf[:e + 1]
            if raw.lower().startswith("plot"):
                frame = parse_payload(raw)
                if frame is None:
                    self.bad += 1
                else:
                    out.append(frame)
        return out


# ----------------------------------------------------------------------------
# 误差统计
# ----------------------------------------------------------------------------
class WheelAcc:
    __slots__ = ("n", "skipped", "max_abs", "sum_abs", "sum_sq", "sum_enc", "sum_sen")

    def __init__(self):
        self.n = 0
        self.skipped = 0
        self.max_abs = 0.0
        self.sum_abs = 0.0
        self.sum_sq = 0.0
        self.sum_enc = 0
        self.sum_sen = 0

    def reset(self):
        self.n = 0
        self.skipped = 0
        self.max_abs = 0.0
        self.sum_abs = 0.0
        self.sum_sq = 0.0
        self.sum_enc = 0
        self.sum_sen = 0

    def add(self, enc: int, sen: int):
        if enc == 0:
            self.skipped += 1
            return
        e = (sen - enc) / abs(enc) * 100.0
        a = abs(e)
        self.n += 1
        self.sum_abs += a
        self.sum_sq += e * e
        self.sum_enc += enc
        self.sum_sen += sen
        if a > self.max_abs:
            self.max_abs = a

    def result(self):
        if self.n == 0:
            return None
        return {
            "n": self.n,
            "skipped": self.skipped,
            "max": self.max_abs,
            "mean": self.sum_abs / self.n,
            "rms": math.sqrt(self.sum_sq / self.n),
            "rpm_enc": self.sum_enc / self.n,   # 有效样本平均有感转速
            "rpm_sen": self.sum_sen / self.n,   # 有效样本平均无感转速
        }


def combine_results(a: WheelAcc, b: WheelAcc):
    n = a.n + b.n
    if n == 0:
        return None
    return {
        "n": n,
        "skipped": a.skipped + b.skipped,
        "max": max(a.max_abs, b.max_abs),
        "mean": (a.sum_abs + b.sum_abs) / n,
        "rms": math.sqrt((a.sum_sq + b.sum_sq) / n),
        "rpm_enc": (a.sum_enc + b.sum_enc) / n,
        "rpm_sen": (a.sum_sen + b.sum_sen) / n,
    }


def fmt_pct(v):
    if v is None:
        return "—"
    return "%.2f%%" % v


# ----------------------------------------------------------------------------
# xlsx 导出
# ----------------------------------------------------------------------------
def build_export_rows(rl, rr, ra):
    """组装三行导出数据（表头 + 左轮/右轮/综合），ra 必须非 None。"""
    recs = (("左轮", rl), ("右轮", rr), ("综合", ra))
    return [
        {
            "wheel": name,
            "rpm_enc": res["rpm_enc"] if res else None,
            "rpm_sen": res["rpm_sen"] if res else None,
            "max": res["max"] if res else None,
            "mean": res["mean"] if res else None,
            "rms": res["rms"] if res else None,
            "n": res["n"] if res else 0,
            "skipped": res["skipped"] if res else 0,
        }
        for name, res in recs
    ]


def write_result_xlsx(path, duration, rl, rr, ra, exported_at=None):
    """写出录制结果的 xlsx 文件（录制窗口内的平均转速 + 每轮三项误差）。

    rl/rr 为 WheelAcc.result()，ra 为 combine_results()，ra 必须非 None。
    返回 path，便于调用方提示用户。
    """
    if not XLSX_OK:
        raise RuntimeError("缺少 openpyxl，请先执行：python -m pip install openpyxl")
    if ra is None:
        raise ValueError("没有有效样本，无法导出")

    wb = Workbook()
    ws = wb.active
    ws.title = "录制结果"

    thin = Side(style="thin", color="E5E7EB")
    border = Border(left=thin, right=thin, top=thin, bottom=thin)
    head_fill = PatternFill("solid", fgColor="EFF6FF")
    title_font = Font(name="Microsoft YaHei UI", size=13, bold=True, color="111827")
    meta_key_font = Font(name="Microsoft YaHei UI", size=10, color="6B7280")
    meta_val_font = Font(name="Microsoft YaHei UI", size=10, color="111827")
    head_font = Font(name="Microsoft YaHei UI", size=10, bold=True, color="111827")
    body_font = Font(name="Microsoft YaHei UI", size=10, color="111827")
    note_font = Font(name="Microsoft YaHei UI", size=9, color="6B7280")
    center = Alignment(horizontal="center", vertical="center")

    ws["A1"] = "02F 无感测速监视 · 录制结果"
    ws["A1"].font = title_font
    ws.row_dimensions[1].height = 24

    ts = exported_at or time.strftime("%Y-%m-%d %H:%M:%S")
    meta = (
        ("导出时间", ts),
        ("录制用时 (s)", round(float(duration), 2)),
        ("有效样本", ra["n"]),
        ("剔除样本 (编码器=0)", ra["skipped"]),
    )
    for i, (k, v) in enumerate(meta, start=2):
        ws.cell(row=i, column=1, value=k).font = meta_key_font
        c = ws.cell(row=i, column=2, value=v)
        c.font = meta_val_font
        c.alignment = Alignment(horizontal="left")

    headers = (
        "轮子", "平均有感转速 (rpm)", "平均无感转速 (rpm)",
        "最大相对误差 (%)", "平均相对误差 (%)", "相对误差均方根 (%)",
        "有效样本", "剔除 (编码器=0)",
    )
    head_row = 7
    for j, h in enumerate(headers, start=1):
        c = ws.cell(row=head_row, column=j, value=h)
        c.font = head_font
        c.fill = head_fill
        c.border = border
        c.alignment = center

    rows = build_export_rows(rl, rr, ra)
    for i, rec in enumerate(rows, start=head_row + 1):
        vals = (
            rec["wheel"], rec["rpm_enc"], rec["rpm_sen"],
            rec["max"], rec["mean"], rec["rms"],
            rec["n"], rec["skipped"],
        )
        for j, v in enumerate(vals, start=1):
            c = ws.cell(row=i, column=j, value=v)
            c.font = body_font
            c.border = border
            if j == 1:
                c.alignment = Alignment(horizontal="left", vertical="center")
                c.font = Font(name="Microsoft YaHei UI", size=10, bold=True, color="111827")
            elif j in (2, 3):
                c.number_format = "0.00"
                c.alignment = Alignment(horizontal="right")
            elif j in (4, 5, 6):
                c.number_format = "0.0000"
                c.alignment = Alignment(horizontal="right")
            else:
                c.number_format = "0"
                c.alignment = Alignment(horizontal="center")

    note_row = head_row + len(rows) + 2
    notes = (
        "相对误差 = (无感 − 有感) / |有感| × 100%；最大/平均按绝对值统计，均方根按误差平方平均后开方。",
        "平均转速为录制窗口内（不含暂停时段）有效样本（编码器≠0）的算术平均，单位 rpm；综合为两轮有效样本合并。",
        "编码器读数为 0 的样本不计入误差与平均转速，仅计入剔除样本数。",
    )
    for i, txt in enumerate(notes):
        c = ws.cell(row=note_row + i, column=1, value=txt)
        c.font = note_font
        c.alignment = Alignment(horizontal="left")

    widths = (20, 21, 21, 19, 19, 21, 12, 16)
    for j, w in enumerate(widths, start=1):
        ws.column_dimensions[chr(64 + j)].width = w

    wb.save(path)
    return path


# ----------------------------------------------------------------------------
# 数据源
# ----------------------------------------------------------------------------
class SerialSource(threading.Thread):
    """后台线程读串口并切出示波帧，丢进队列。"""

    def __init__(self, ser, out_q):
        super().__init__(daemon=True)
        self.ser = ser
        self.q = out_q
        self.stop_evt = threading.Event()
        self.error = None
        self.decoder = FrameDecoder()
        self.rx_frames = 0
        self.rx_bytes = 0

    def stop(self):
        self.stop_evt.set()
        try:
            self.ser.close()
        except Exception:
            pass

    def run(self):
        try:
            while not self.stop_evt.is_set():
                try:
                    n = self.ser.in_waiting or 1
                    chunk = self.ser.read(n)
                except Exception as exc:
                    if not self.stop_evt.is_set():
                        self.error = str(exc)
                    break
                if not chunk:
                    continue
                self.rx_bytes += len(chunk)
                now = time.monotonic()
                for frame in self.decoder.feed(chunk):
                    self.rx_frames += 1
                    try:
                        self.q.put_nowait((now, frame))
                    except queue.Full:
                        pass
        except Exception as exc:  # 兜底，保证界面能知道线程挂了
            self.error = str(exc)


class DemoSource(threading.Thread):
    """无硬件演示：按 16.7Hz 生成带偏置/噪声的两段式无感转速。"""

    def __init__(self, out_q, seed=7):
        super().__init__(daemon=True)
        self.q = out_q
        self.stop_evt = threading.Event()
        self.error = None
        self.rx_frames = 0
        self.rx_bytes = 0
        self.seed = seed

    def stop(self):
        self.stop_evt.set()

    def run(self):
        rng = random.Random(self.seed)
        t0 = time.monotonic()
        nxt = t0
        while not self.stop_evt.is_set():
            now = time.monotonic()
            if now < nxt:
                time.sleep(min(0.01, nxt - now))
                continue
            nxt += 0.06
            t = now - t0
            base_l = 250 + 210 * math.sin(2 * math.pi * t / 16.0) + 30 * math.sin(2 * math.pi * t / 3.1)
            base_r = 245 + 205 * math.sin(2 * math.pi * t / 16.0 + 0.15) + 25 * math.sin(2 * math.pi * t / 2.7)
            vals = []
            for base in (base_l, base_r):
                # 编码器：2.94rpm/计数 量化 + 低速时为 0（用来验证剔除逻辑）
                enc = int(round(base / 2.94) * 2.94 + rng.gauss(0, 1.5))
                if abs(base) < 12:
                    enc = 0
                # 无感：低速段偏置小、高速段噪声大，接近两段式实际表现
                if abs(base) < 200:
                    sen = base * 0.96 + 3.0 + rng.gauss(0, 5.5)
                else:
                    sen = base * 1.015 - 2.5 + rng.gauss(0, 11.0)
                vals.append((int(enc), int(round(sen))))
            frame = Frame(vals[0][0], vals[0][1], vals[1][0], vals[1][1])
            try:
                self.q.put_nowait((now, frame))
                self.rx_frames += 1
            except queue.Full:
                pass


# ----------------------------------------------------------------------------
# 界面
# ----------------------------------------------------------------------------
WINDOW_S = 10.0  # 实时曲线窗口（秒）


class ScopeApp:
    def __init__(self, root: tk.Tk, demo=False, port=None, baud=9600):
        self.root = root
        self.demo_mode = demo
        self.q = queue.Queue(maxsize=2000)
        self.source = None
        self.ser = None

        # 采集状态
        self.paused = False
        self._pause_total = 0.0
        self._pause_started = 0.0
        self.recording = False
        self._rec_start_vt = 0.0
        self._rec_end_vt = None
        self._has_rec_result = False
        self._export_ready = False
        self.last_frame = None
        self.history = deque(maxlen=800)  # (虚拟时间, Frame)
        self.acc_l = WheelAcc()
        self.acc_r = WheelAcc()
        self.rx_total = 0
        self.bad_frames = 0
        self._frame_times = deque(maxlen=240)
        self._last_stats_ui = 0.0
        self._last_conn_msg = ""
        self._port_labels = None
        self._last_port_sig = None
        self._last_port_refresh = time.monotonic()

        root.title("02F 无感测速监视")
        root.configure(bg=BG)
        root.geometry("1000x840")
        root.minsize(920, 780)

        self._init_style()
        self._build_ui()
        self._refresh_ports(select_port=port)
        self._refresh_controls()
        if baud:
            self.baud_var.set(str(baud))

        root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._poll()
        if demo:
            self.root.after(150, self._start_demo)

    # ------------------------------------------------------------------ 样式
    def _init_style(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure(
            "Clean.TCombobox",
            fieldbackground=BG, background=BG, foreground=TEXT,
            arrowcolor=MUTED, bordercolor=BORDER, lightcolor=BG, darkcolor=BG,
            padding=5,
        )
        style.map(
            "Clean.TCombobox",
            fieldbackground=[("disabled", "#F9FAFB"), ("readonly", BG)],
            foreground=[("disabled", FAINT), ("readonly", TEXT)],
            selectbackground=[("readonly", BG)],
            selectforeground=[("readonly", TEXT)],
            bordercolor=[("focus", ACCENT)],
        )
        self.root.option_add("*TCombobox*Listbox.background", BG)
        self.root.option_add("*TCombobox*Listbox.foreground", TEXT)
        self.root.option_add("*TCombobox*Listbox.selectBackground", ACCENT_SOFT)
        self.root.option_add("*TCombobox*Listbox.selectForeground", TEXT)
        self.root.option_add("*TCombobox*Listbox.font", font(10))

    def _button(self, parent, text, command, accent=False, small=False, width=None):
        padx = 10 if small else 16
        pady = 4 if small else 7
        size = 9 if small else 10
        btn = tk.Button(
            parent, text=text, command=command, font=font(size),
            relief="flat", bd=0, cursor="hand2", padx=padx, pady=pady,
            bg=ACCENT if accent else BG,
            fg="#FFFFFF" if accent else TEXT,
            activebackground="#1D4ED8" if accent else "#F3F4F6",
            activeforeground="#FFFFFF" if accent else TEXT,
            highlightthickness=1,
            highlightbackground=ACCENT if accent else BORDER,
            highlightcolor=ACCENT if accent else BORDER,
            disabledforeground=FAINT,
        )
        if width:
            btn.configure(width=width)
        return btn

    def _card(self, parent):
        frame = tk.Frame(parent, bg=BG, highlightbackground=BORDER,
                         highlightcolor=BORDER, highlightthickness=1)
        return frame

    # ------------------------------------------------------------------ 布局
    def _build_ui(self):
        main = tk.Frame(self.root, bg=BG)
        main.pack(fill="both", expand=True, padx=24, pady=14)

        # ---------- 标题栏 ----------
        header = tk.Frame(main, bg=BG)
        header.pack(fill="x")
        title_box = tk.Frame(header, bg=BG)
        title_box.pack(side="left")
        tk.Label(title_box, text="02F 无感测速监视", bg=BG, fg=TEXT,
                 font=font(17, "bold")).pack(anchor="w")
        tk.Label(title_box, text="蓝牙示波帧 · 有感（编码器） vs 无感（两段式 Sen）",
                 bg=BG, fg=MUTED, font=font(9)).pack(anchor="w", pady=(2, 0))
        self.rate_var = tk.StringVar(value="帧率 -- · 已收 0 帧")
        tk.Label(header, textvariable=self.rate_var, bg=BG, fg=MUTED,
                 font=font(9, mono=True)).pack(side="right", anchor="s", pady=(0, 2))

        # ---------- 串口连接栏 ----------
        conn_card = self._card(main)
        conn_card.pack(fill="x", pady=(10, 0))
        conn = tk.Frame(conn_card, bg=BG)
        conn.pack(fill="x", padx=12, pady=6)

        tk.Label(conn, text="串口", bg=BG, fg=MUTED, font=font(9)).pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(conn, textvariable=self.port_var, state="readonly",
                                    width=34, style="Clean.TCombobox", font=font(9))
        self.port_cb.pack(side="left", padx=(8, 6))
        self.btn_refresh = self._button(conn, "刷新", self._on_refresh, small=True)
        self.btn_refresh.pack(side="left")

        tk.Label(conn, text="波特率", bg=BG, fg=MUTED, font=font(9)).pack(side="left", padx=(16, 0))
        self.baud_var = tk.StringVar(value="9600")
        self.baud_cb = ttk.Combobox(conn, textvariable=self.baud_var, width=8,
                                    values=("9600", "19200", "38400", "57600", "115200", "460800"),
                                    style="Clean.TCombobox", font=font(9, mono=True))
        self.baud_cb.pack(side="left", padx=(8, 10))

        self.btn_connect = self._button(conn, "连接", self._toggle_connect, small=True)
        self.btn_connect.pack(side="left")

        self.conn_msg = tk.Label(conn, text="未连接", bg=BG, fg=MUTED, font=font(9))
        self.conn_msg.pack(side="right")
        self.conn_dot = tk.Label(conn, text="●", bg=BG, fg=FAINT, font=font(9))
        self.conn_dot.pack(side="right", padx=(0, 5))

        # ---------- 录制 / 暂停 ----------
        controls = tk.Frame(main, bg=BG)
        controls.pack(fill="x", pady=(10, 0))
        self.btn_record = self._button(controls, "录制", self._toggle_record, accent=True, width=10)
        self.btn_record.pack(side="left")
        self.btn_pause = self._button(controls, "暂停", self._toggle_pause, width=8)
        self.btn_pause.pack(side="left", padx=(10, 0))
        self.rec_status_var = tk.StringVar(value="请先连接蓝牙串口")
        tk.Label(controls, textvariable=self.rec_status_var, bg=BG, fg=MUTED,
                 font=font(9, mono=True)).pack(side="right")

        # ---------- 实时曲线 ----------
        chart_card = self._card(main)
        chart_card.pack(fill="both", expand=True, pady=(10, 0))
        chart_box = tk.Frame(chart_card, bg=BG)
        chart_box.pack(fill="both", expand=True, padx=12, pady=8)

        chead = tk.Frame(chart_box, bg=BG)
        chead.pack(fill="x")
        tk.Label(chead, text="实时曲线", bg=BG, fg=TEXT, font=font(10, "bold")).pack(side="left")
        tk.Label(chead, text="━ 有感（编码器）", bg=BG, fg=ENC_COLOR,
                 font=font(9)).pack(side="left", padx=(14, 0))
        tk.Label(chead, text="━ 无感（Sen）", bg=BG, fg=SEN_COLOR,
                 font=font(9)).pack(side="left", padx=(8, 0))

        self.plot_wheel = "L"
        self.wheel_btns = {}
        for key, label in (("R", "右轮"), ("L", "左轮")):
            b = self._button(chead, label, lambda k=key: self._set_wheel(k), small=True, width=4)
            b.pack(side="right", padx=(6, 0))
            self.wheel_btns[key] = b
        self._style_wheel_btns()

        self.canvas = tk.Canvas(chart_box, bg=BG, highlightthickness=0, height=215)
        self.canvas.pack(fill="both", expand=True, pady=(6, 0))
        self.canvas.bind("<Configure>", lambda _e: self._draw_chart())

        # ---------- 当前读数 ----------
        read_row = tk.Frame(main, bg=BG)
        read_row.pack(fill="x", pady=(8, 0))
        read_row.columnconfigure(0, weight=1, uniform="w")
        read_row.columnconfigure(1, weight=1, uniform="w")

        self.read_vars = {}
        for col, (key, name) in enumerate((("L", "左轮"), ("R", "右轮"))):
            card = self._card(read_row)
            card.grid(row=0, column=col, sticky="nsew", padx=(0, 6) if col == 0 else (6, 0))
            box = tk.Frame(card, bg=BG)
            box.pack(fill="x", padx=12, pady=6)
            tk.Label(box, text=name, bg=BG, fg=TEXT, font=font(10, "bold")).pack(side="left")
            v = {}
            for label, fg, mono in (("有感", TEXT, True), ("无感", SEN_COLOR, True),
                                    ("相对误差", SEN_COLOR, True)):
                tk.Label(box, text=label, bg=BG, fg=FAINT, font=font(9)).pack(
                    side="left", padx=(16 if label == "有感" else 14, 4))
                var = tk.StringVar(value="—")
                tk.Label(box, textvariable=var, bg=BG, fg=fg,
                         font=font(11, "bold", mono=mono)).pack(side="left")
                v[label] = var
            self.read_vars[key] = v

        # ---------- 录制结果 ----------
        stats_card = self._card(main)
        stats_card.pack(fill="x", pady=(8, 0))
        sbox = tk.Frame(stats_card, bg=BG)
        sbox.pack(fill="x", padx=14, pady=8)

        shead = tk.Frame(sbox, bg=BG)
        shead.pack(fill="x")
        tk.Label(shead, text="录制结果", bg=BG, fg=TEXT, font=font(11, "bold")).pack(side="left")
        self.summary_var = tk.StringVar(value="点击“录制”开始采集，结束录制后在此汇总")
        self.summary_lbl = tk.Label(shead, textvariable=self.summary_var, bg=BG,
                                    fg=MUTED, font=font(9))
        self.btn_export = self._button(shead, "导出", self._export_result,
                                       accent=True, small=True, width=6)
        self.btn_export.pack(side="right")
        self._refresh_export_btn()
        self.summary_lbl.pack(side="right", padx=(0, 8))

        tiles = tk.Frame(sbox, bg=BG)
        tiles.pack(fill="x", pady=(6, 4))
        for i in range(3):
            tiles.columnconfigure(i, weight=1, uniform="t")
        self.tile_vars = {}
        for i, (key, caption) in enumerate((
            ("max", "最大相对误差"),
            ("mean", "平均相对误差"),
            ("rms", "相对误差均方根"),
        )):
            cell = tk.Frame(tiles, bg=BG)
            cell.grid(row=0, column=i, sticky="w")
            tk.Label(cell, text=caption, bg=BG, fg=MUTED, font=font(9)).pack(anchor="w")
            var = tk.StringVar(value="—")
            tk.Label(cell, textvariable=var, bg=BG, fg=ACCENT,
                     font=font(20, "bold", mono=True)).pack(anchor="w")
            self.tile_vars[key] = var

        tk.Frame(sbox, bg=BORDER, height=1).pack(fill="x", pady=(2, 6))

        table = tk.Frame(sbox, bg=BG)
        table.pack(fill="x")
        cols = ("max", "mean", "rms", "n")
        heads = ("最大相对误差", "平均相对误差", "相对误差均方根", "有效样本")
        tk.Label(table, text="", bg=BG, width=6).grid(row=0, column=0, sticky="w")
        for c, head in enumerate(heads, start=1):
            tk.Label(table, text=head, bg=BG, fg=FAINT, font=font(8)).grid(
                row=0, column=c, sticky="w", padx=(0, 26))
        self.stat_cells = {}
        for r, (row_key, row_name) in enumerate((("L", "左轮"), ("R", "右轮"), ("ALL", "综合")),
                                                start=1):
            tk.Label(table, text=row_name, bg=BG, fg=TEXT, font=font(9)).grid(
                row=r, column=0, sticky="w", pady=1)
            for c, col_key in enumerate(cols, start=1):
                var = tk.StringVar(value="—")
                tk.Label(table, textvariable=var, bg=BG, fg=TEXT,
                         font=font(9, mono=True)).grid(row=r, column=c, sticky="w",
                                                       padx=(0, 26), pady=1)
                self.stat_cells[(row_key, col_key)] = var

        tk.Label(
            sbox,
            text="相对误差 = (无感 − 有感) / |有感| × 100%；最大/平均按绝对值统计，均方根按误差平方平均开方；编码器读数为 0 的样本剔除不计。",
            bg=BG, fg=FAINT, font=font(8), anchor="w",
        ).pack(fill="x", pady=(4, 0))

    # ------------------------------------------------------------------ 串口列表
    @staticmethod
    def _port_signature(ports):
        return tuple((p.device, (p.description or "").strip()) for p in ports)

    def _selected_device(self):
        idx = self.port_cb.current()
        if 0 <= idx < len(self._ports):
            return self._ports[idx][0]
        return None

    def _preferred_port_index(self):
        # 优先蓝牙串口（HC-05/06 常见描述，兼容中英文），其次 CH340
        for i, (_dev, desc, _vid, _pid) in enumerate(self._ports):
            low = desc.lower()
            if "bluetooth" in low or "蓝牙" in desc or "hc-0" in low:
                return i
        for i, (_dev, _desc, vid, pid) in enumerate(self._ports):
            if (vid, pid) in ((0x1A86, 0x7523), (0x1A86, 0x55D4)):
                return i
        return 0

    def _refresh_ports(self, select_port=None):
        if not SERIAL_OK:
            self._ports = []
            self._port_labels = ["缺少 pyserial（pip install pyserial）"]
            self.port_cb["values"] = self._port_labels
            self.port_cb.current(0)
            self._refresh_connect_btn()
            return
        try:
            ports = list(list_ports.comports())
        except Exception:
            ports = []
        self._last_port_sig = self._port_signature(ports)
        self._ports = []
        labels = []
        for p in ports:
            desc = (p.description or "").strip()
            label = "%s · %s" % (p.device, desc) if desc else p.device
            self._ports.append((p.device, desc, p.vid or 0, p.pid or 0))
            labels.append(label)

        if labels:
            new_labels = labels
        else:
            new_labels = ["未发现蓝牙串口 · 请先在系统里配对蓝牙模块"]
        if new_labels != self._port_labels:
            self._port_labels = new_labels
            self.port_cb["values"] = new_labels

        if not self._ports:
            self.port_cb.current(0)
            if self.source is None:
                self._set_conn_status("off", "未发现蓝牙串口 · 配对后自动出现")
            self._refresh_connect_btn()
            return

        pick = None
        if select_port:
            target = select_port.upper()
            for i, (dev, _d, _v, _p) in enumerate(self._ports):
                if dev.upper() == target:
                    pick = i
                    break
        if pick is None:
            pick = self._preferred_port_index()
        self.port_cb.current(pick)
        if self.source is None:
            self._set_conn_status("off", "未连接")
        self._refresh_connect_btn()

    def _maybe_auto_refresh_ports(self, now):
        """未连接时每 1.5 s 查一次串口表：蓝牙配对后 COM 口会自动出现并被选中。"""
        if self.source is not None or self.demo_mode or not SERIAL_OK:
            return
        if now - self._last_port_refresh < 1.5:
            return
        self._last_port_refresh = now
        try:
            if "pressed" in self.port_cb.state() or self.root.grab_current() is not None:
                return  # 下拉框正开着，别打断用户选择
        except Exception:
            pass
        try:
            ports = list(list_ports.comports())
        except Exception:
            ports = []
        if self._port_signature(ports) == self._last_port_sig:
            return
        cur = self._selected_device()
        self._refresh_ports(select_port=cur)

    def _on_refresh(self):
        if self.source is not None:
            return
        self._last_port_refresh = time.monotonic()
        self._refresh_ports(select_port=self._selected_device())

    # ------------------------------------------------------------------ 连接
    def _set_conn_status(self, state, text):
        color = {"on": OK_COLOR, "err": DANGER, "demo": ACCENT}.get(state, FAINT)
        self.conn_dot.configure(fg=color)
        self.conn_msg.configure(text=text, fg=TEXT if state in ("on", "demo") else MUTED)
        self._last_conn_msg = text

    def _set_port_widgets_enabled(self, enabled):
        state = "readonly" if enabled else "disabled"
        self.port_cb.configure(state=state)
        self.baud_cb.configure(state="normal" if enabled else "disabled")
        self.btn_refresh.configure(state="normal" if enabled else "disabled")

    @staticmethod
    def _style_disabled_btn(btn):
        btn.configure(state="disabled", bg="#F3F4F6", fg=FAINT,
                      highlightbackground=BORDER, highlightcolor=BORDER, cursor="arrow")

    def _refresh_connect_btn(self):
        btn = self.btn_connect
        if self.source is not None:
            btn.configure(state="normal", text="断开", bg=BG, fg=TEXT,
                          activebackground="#F3F4F6", activeforeground=TEXT,
                          highlightbackground=BORDER, highlightcolor=BORDER, cursor="hand2")
        elif self.demo_mode or len(self._ports) > 0:
            btn.configure(state="normal", text="连接", bg=BG, fg=TEXT,
                          activebackground="#F3F4F6", activeforeground=TEXT,
                          highlightbackground=BORDER, highlightcolor=BORDER, cursor="hand2")
        else:
            btn.configure(text="连接")
            self._style_disabled_btn(btn)

    def _refresh_record_btn(self):
        btn = self.btn_record
        if self.recording:
            btn.configure(state="normal", text="结束录制", bg=DANGER,
                          activebackground="#B91C1C", activeforeground="#FFFFFF",
                          fg="#FFFFFF", highlightbackground=DANGER, highlightcolor=DANGER,
                          cursor="hand2")
        elif self.source is not None:
            btn.configure(state="normal", text="录制", bg=ACCENT,
                          activebackground="#1D4ED8", activeforeground="#FFFFFF",
                          fg="#FFFFFF", highlightbackground=ACCENT, highlightcolor=ACCENT,
                          cursor="hand2")
        else:
            btn.configure(text="录制")
            self._style_disabled_btn(btn)

    def _refresh_pause_btn(self):
        btn = self.btn_pause
        if self.source is None:
            self._style_disabled_btn(btn)
        elif self.paused:
            btn.configure(state="normal", text="继续", bg=ACCENT_SOFT, fg=ACCENT,
                          activebackground=ACCENT_SOFT, activeforeground=ACCENT,
                          highlightbackground=ACCENT, highlightcolor=ACCENT, cursor="hand2")
        else:
            btn.configure(state="normal", text="暂停", bg=BG, fg=TEXT,
                          activebackground="#F3F4F6", activeforeground=TEXT,
                          highlightbackground=BORDER, highlightcolor=BORDER, cursor="hand2")

    def _refresh_export_btn(self):
        """录制完成且有有效样本后才点亮“导出”，其余状态置灰。"""
        btn = self.btn_export
        if self._export_ready and not self.recording:
            btn.configure(state="normal", bg=ACCENT, fg="#FFFFFF",
                          activebackground="#1D4ED8", activeforeground="#FFFFFF",
                          highlightbackground=ACCENT, highlightcolor=ACCENT, cursor="hand2")
        else:
            self._style_disabled_btn(btn)

    def _refresh_controls(self):
        self._refresh_record_btn()
        self._refresh_pause_btn()
        if self.source is None and not self.recording and not self._has_rec_result:
            self.rec_status_var.set("请先连接蓝牙串口")

    def _toggle_connect(self):
        if self.source is not None:
            self._disconnect()
        else:
            if self.demo_mode:
                self._start_demo()
            else:
                self._connect_serial()

    def _connect_serial(self):
        if not SERIAL_OK:
            messagebox.showerror("缺少 pyserial",
                                 "尚未安装 pyserial。\n请执行：python -m pip install pyserial")
            return
        idx = self.port_cb.current()
        if idx < 0 or idx >= len(self._ports):
            messagebox.showwarning("没有串口",
                                   "没有可用蓝牙串口。\n请先在系统设置里配对蓝牙模块（如 HC-05/HC-06），\n"
                                   "配对成功后串口会自动出现在列表里，再点“连接”。")
            return
        device = self._ports[idx][0]
        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("波特率错误", "波特率必须是整数，例如 9600。")
            return
        try:
            ser = serial.Serial(device, baud, bytesize=8, parity="N", stopbits=1,
                                timeout=0.05, xonxoff=False, rtscts=False)
        except Exception as exc:
            self._set_conn_status("err", "打开失败")
            messagebox.showerror("打开串口失败",
                                 "无法打开 %s：%s\n\n常见原因：串口号被串口助手占用、蓝牙未配对/未连接、线没接好。"
                                 % (device, exc))
            return
        self.ser = ser
        self._start_source(SerialSource(ser, self.q))
        self._set_conn_status("on", "已连接 %s @ %d" % (device, baud))
        self._set_port_widgets_enabled(False)
        self._refresh_connect_btn()
        self._refresh_controls()

    def _start_demo(self):
        self._start_source(DemoSource(self.q))
        self._set_conn_status("demo", "演示数据源（模拟示波帧）")
        self._set_port_widgets_enabled(False)
        self._refresh_connect_btn()
        self._refresh_controls()

    def _start_source(self, src):
        self.source = src
        src.start()

    def _disconnect(self):
        if self.recording:
            self._stop_recording()
        if self.paused:
            self.paused = False
            self._pause_total += time.monotonic() - self._pause_started
        src = self.source
        self.source = None
        if src is not None:
            try:
                src.stop()
            except Exception:
                pass
            src.join(timeout=0.5)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        while True:
            try:
                self.q.get_nowait()
            except queue.Empty:
                break
        self._set_conn_status("off", "未连接")
        self._set_port_widgets_enabled(True)
        self._frame_times.clear()
        self._refresh_connect_btn()
        self._refresh_controls()

    # ------------------------------------------------------------------ 录制 / 暂停
    def _vt_frozen(self):
        """虚拟时钟：暂停期间不前进。"""
        if self.paused:
            return self._pause_started - self._pause_total
        return time.monotonic() - self._pause_total

    def _toggle_record(self):
        if self.recording:
            self._stop_recording()
        elif self.source is not None:
            self._start_recording()

    def _start_recording(self):
        if self.source is None:          # 没连蓝牙/串口不允许开始录制
            return
        if self.paused:
            self._toggle_pause()
        self.recording = True
        self._has_rec_result = False
        self._rec_start_vt = self._vt_frozen()
        self._rec_end_vt = None
        self.acc_l.reset()
        self.acc_r.reset()
        self.history.clear()
        self.rx_total = 0
        self.bad_frames = 0
        self._last_stats_ui = 0.0
        self._export_ready = False
        self._refresh_record_btn()
        self._refresh_export_btn()
        self.rec_status_var.set("录制中 0.0 s")
        self.summary_var.set("录制中…")
        self._fill_stats_ui(None, None, None, "录制中…")
        self._update_readouts(None)
        self._draw_chart()

    def _stop_recording(self):
        if not self.recording:
            return
        self.recording = False
        self._rec_end_vt = self._vt_frozen()
        self._has_rec_result = True
        self._refresh_record_btn()
        duration = max(0.0, self._rec_end_vt - self._rec_start_vt)
        self.rec_status_var.set("录制完成 %.1f s" % duration)
        rl, rr, ra = self.acc_l.result(), self.acc_r.result(), combine_results(self.acc_l, self.acc_r)
        if ra is None:
            summary = "录制结果 · 用时 %.1f s · 无有效样本（编码器均为 0 或未收到示波帧）" % duration
        else:
            summary = "录制结果 · 用时 %.1f s · 有效样本 %d · 剔除(编码器=0) %d" % (
                duration, ra["n"], ra["skipped"])
        self.summary_var.set(summary)
        self._fill_stats_ui(rl, rr, ra, summary)
        self._export_ready = ra is not None
        self._refresh_export_btn()

    def _toggle_pause(self):
        if self.source is None and not self.paused:
            return
        if not self.paused:
            self.paused = True
            self._pause_started = time.monotonic()
        else:
            self.paused = False
            self._pause_total += time.monotonic() - self._pause_started
        self._refresh_pause_btn()
        self._draw_chart()

    # ------------------------------------------------------------------ 结果区刷新
    def _fill_stats_ui(self, rl, rr, ra, summary):
        self.tile_vars["max"].set(fmt_pct(ra["max"]) if ra else "—")
        self.tile_vars["mean"].set(fmt_pct(ra["mean"]) if ra else "—")
        self.tile_vars["rms"].set(fmt_pct(ra["rms"]) if ra else "—")
        for key, res in (("L", rl), ("R", rr), ("ALL", ra)):
            if res is None:
                vals = {"max": "—", "mean": "—", "rms": "—", "n": "0" if key != "ALL" or ra is None else "0"}
            else:
                vals = {
                    "max": fmt_pct(res["max"]),
                    "mean": fmt_pct(res["mean"]),
                    "rms": fmt_pct(res["rms"]),
                    "n": str(res["n"]),
                }
            for ck in ("max", "mean", "rms", "n"):
                self.stat_cells[(key, ck)].set(vals[ck])
        if summary is not None:
            self.summary_var.set(summary)

    # ------------------------------------------------------------------ 导出
    def _export_result(self):
        if self.recording:
            messagebox.showinfo("正在录制", "请先点“结束录制”，再导出结果。", parent=self.root)
            return
        if not self._has_rec_result:
            messagebox.showinfo("暂无结果", "请先完成一次录制，再点“导出”。", parent=self.root)
            return
        if not XLSX_OK:
            messagebox.showerror("缺少 openpyxl",
                                 "尚未安装 openpyxl，无法写出 xlsx。\n请执行：python -m pip install openpyxl",
                                 parent=self.root)
            return
        rl, rr, ra = self.acc_l.result(), self.acc_r.result(), combine_results(self.acc_l, self.acc_r)
        if ra is None:
            messagebox.showwarning("没有有效样本",
                                   "本次录制没有有效样本（编码器读数均为 0 或未收到示波帧），无法导出统计。",
                                   parent=self.root)
            return
        duration = max(0.0, (self._rec_end_vt if self._rec_end_vt is not None else self._vt_frozen())
                       - self._rec_start_vt)
        default_name = "02F_测速结果_%s.xlsx" % time.strftime("%Y%m%d_%H%M%S")
        path = filedialog.asksaveasfilename(
            parent=self.root, title="导出录制结果", defaultextension=".xlsx",
            initialfile=default_name,
            filetypes=[("Excel 工作簿", "*.xlsx"), ("所有文件", "*.*")],
        )
        if not path:
            return
        if not path.lower().endswith(".xlsx"):
            path += ".xlsx"
        try:
            write_result_xlsx(path, duration, rl, rr, ra)
        except Exception as exc:
            messagebox.showerror("导出失败", "无法写入文件：\n%s\n\n%s" % (path, exc), parent=self.root)
            return
        messagebox.showinfo("导出成功", "录制结果已导出：\n%s" % path, parent=self.root)

    # ------------------------------------------------------------------ 读数 / 曲线
    def _update_readouts(self, frame):
        for key in ("L", "R"):
            if frame is None:
                self.read_vars[key]["有感"].set("—")
                self.read_vars[key]["无感"].set("—")
                self.read_vars[key]["相对误差"].set("—")
                continue
            enc = frame.enc_l if key == "L" else frame.enc_r
            sen = frame.sen_l if key == "L" else frame.sen_r
            err = "—" if enc == 0 else "%+.2f%%" % ((sen - enc) / abs(enc) * 100.0)
            self.read_vars[key]["有感"].set("%+d rpm" % enc)
            self.read_vars[key]["无感"].set("%+d rpm" % sen)
            self.read_vars[key]["相对误差"].set(err)

    def _set_wheel(self, key):
        self.plot_wheel = key
        self._style_wheel_btns()
        self._draw_chart()

    def _style_wheel_btns(self):
        for k, b in self.wheel_btns.items():
            active = (k == self.plot_wheel)
            b.configure(bg=ACCENT_SOFT if active else BG,
                        fg=ACCENT if active else MUTED,
                        highlightbackground=ACCENT if active else BORDER)

    def _draw_chart(self):
        c = self.canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 80 or h < 80:
            return
        ml, mr, mt, mb = 58, 16, 12, 24
        pw = w - ml - mr
        ph = h - mt - mb

        if not self.history:
            c.create_text(w / 2, h / 2, text="等待示波帧…", fill=FAINT, font=font(10))
            return

        pts = list(self.history)
        t_last = pts[-1][0]
        x0 = (t_last - WINDOW_S) if self.recording else (t_last - WINDOW_S)
        x1 = t_last
        if x1 - x0 < 1e-6:
            x0 = x1 - 1.0
        sel = self.plot_wheel
        series = []
        for t, fr in pts:
            if t < x0:
                continue
            enc = fr.enc_l if sel == "L" else fr.enc_r
            sen = fr.sen_l if sel == "L" else fr.sen_r
            series.append((t, enc, sen))
        if not series:
            c.create_text(w / 2, h / 2, text="等待示波帧…", fill=FAINT, font=font(10))
            return

        vals = [v for _, e, s in series for v in (e, s)]
        lo, hi = min(vals), max(vals)
        if hi - lo < 40:
            mid = (hi + lo) / 2.0
            lo, hi = mid - 30.0, mid + 30.0
        pad = (hi - lo) * 0.12
        lo -= pad
        hi += pad

        def X(t):
            return ml + (t - x0) / (x1 - x0) * pw

        def Y(v):
            return mt + (hi - v) / (hi - lo) * ph

        c.create_text(6, 4, text="rpm", anchor="nw", fill=FAINT, font=font(8))

        n_h = 4
        for i in range(n_h + 1):
            v = hi - (hi - lo) * i / n_h
            y = Y(v)
            c.create_line(ml, y, ml + pw, y, fill=GRID)
            c.create_text(ml - 8, y, text="%.0f" % v, anchor="e",
                          fill=FAINT, font=font(8, mono=True))

        n_v = 5
        for i in range(n_v + 1):
            t = x0 + (x1 - x0) * i / n_v
            x = X(t)
            c.create_line(x, mt, x, mt + ph, fill=GRID)
            sec = t - x1
            lbl = "0" if i == n_v else "%.0fs" % sec
            c.create_text(x, mt + ph + 12, text=lbl, fill=FAINT, font=font(8, mono=True))

        if lo < 0 < hi:
            y = Y(0)
            c.create_line(ml, y, ml + pw, y, fill="#D1D5DB")

        enc_xy = []
        sen_xy = []
        for t, e, s in series:
            enc_xy.append(X(t))
            enc_xy.append(Y(e))
            sen_xy.append(X(t))
            sen_xy.append(Y(s))

        if len(series) == 1:
            x, ye, ys = enc_xy[0], enc_xy[1], sen_xy[1]
            c.create_oval(x - 2.5, ye - 2.5, x + 2.5, ye + 2.5, fill=ENC_COLOR, outline="")
            c.create_oval(x - 3.5, ys - 3.5, x + 3.5, ys + 3.5, fill=SEN_COLOR, outline="")
        else:
            c.create_line(*enc_xy, fill=ENC_COLOR, width=1.8,
                          joinstyle="round", capstyle="round")
            c.create_line(*sen_xy, fill=SEN_COLOR, width=2.0,
                          joinstyle="round", capstyle="round")

        if self.paused:
            c.create_text(ml + pw - 4, mt + 4, text="已暂停", anchor="ne",
                          fill=MUTED, font=font(9))
        if self.recording:
            c.create_text(ml + 4, mt + 4, text="● 录制中", anchor="nw",
                          fill=DANGER, font=font(9))

    # ------------------------------------------------------------------ 轮询
    def _poll(self):
        now = time.monotonic()
        self._maybe_auto_refresh_ports(now)
        got_new = False
        try:
            while True:
                mono, frame = self.q.get_nowait()
                if self.paused:
                    continue  # 暂停期间收到的帧直接丢弃，不计入曲线与统计
                self.rx_total += 1
                self._frame_times.append(now)
                if self.recording:
                    self.acc_l.add(frame.enc_l, frame.sen_l)
                    self.acc_r.add(frame.enc_r, frame.sen_r)
                vt = mono - self._pause_total
                self.history.append((vt, frame))
                self.last_frame = frame
                got_new = True
        except queue.Empty:
            pass

        if got_new and not self.paused:
            self._update_readouts(self.last_frame)
            self._draw_chart()

        # 录制过程中实时刷新统计（节流）
        if self.recording:
            if now - self._last_stats_ui >= 0.12:
                self._last_stats_ui = now
                dur = max(0.0, self._vt_frozen() - self._rec_start_vt)
                self.rec_status_var.set("录制中 %.1f s%s" % (dur, "（已暂停）" if self.paused else ""))
                rl, rr = self.acc_l.result(), self.acc_r.result()
                ra = combine_results(self.acc_l, self.acc_r)
                summary = "录制中… 用时 %.1f s · 有效样本 %d" % (dur, ra["n"] if ra else 0)
                self._fill_stats_ui(rl, rr, ra, summary)
        elif self._has_rec_result:
            pass
        elif self.source is not None and not self.paused:
            self.rec_status_var.set("未录制")

        # 帧率与连接状态
        while self._frame_times and now - self._frame_times[0] > 2.0:
            self._frame_times.popleft()
        if self.source is not None and not self.paused:
            span = min(2.0, now - self._frame_times[0]) if self._frame_times else 1.0
            fps = len(self._frame_times) / span if span > 0.2 else 0.0
            bad = 0
            if hasattr(self.source, "decoder"):
                bad = self.source.decoder.bad
            text = "帧率 %.1f 帧/s · 已收 %d 帧" % (fps, self.rx_total)
            if bad:
                text += " · 坏帧 %d" % bad
            self.rate_var.set(text)
        elif self.paused:
            self.rate_var.set("已暂停 · 已收 %d 帧" % self.rx_total)

        # 数据源异常退出（拔线等）
        if self.source is not None and not self.source.is_alive():
            err = self.source.error
            self._disconnect()
            if err:
                self._set_conn_status("err", "连接中断：%s" % err)

        self.root.after(40, self._poll)

    # ------------------------------------------------------------------ 关闭
    def _on_close(self):
        try:
            self._disconnect()
        except Exception:
            pass
        try:
            self.root.destroy()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(description="02F 示波帧蓝牙监视器")
    ap.add_argument("-p", "--port", default=None, help="预选串口，如 COM5")
    ap.add_argument("-b", "--baud", type=int, default=9600, help="波特率，默认 9600")
    ap.add_argument("--demo", action="store_true", help="无硬件演示（生成模拟示波帧）")
    args = ap.parse_args()

    root = tk.Tk()
    ScopeApp(root, demo=args.demo, port=args.port, baud=args.baud)
    root.mainloop()


if __name__ == "__main__":
    main()
