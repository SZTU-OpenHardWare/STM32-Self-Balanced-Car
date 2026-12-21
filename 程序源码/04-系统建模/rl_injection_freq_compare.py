# -*- coding: utf-8 -*-
"""对比 500 Hz / 1000 Hz 方波注入的 R 估计精度。

模型尽量复现当前 07F 的固定点链路：
  * 20 kHz 电流环，PI 输出 + 方波注入直接写 CCR
  * 50 us ZOH（电压按载波周期保持）
  * 100 us 电流 RC，20 kHz 采样，12 bit ADC 量化
  * 中心差分 RC 逆滤波（Q10，按固件整数移位）
  * 40 点 / 2 ms 同步平均 + RL 最小二乘（1000 Hz 另测 1 ms 窗）
  * R 结果 1/8 慢平滑，与 RId_ProcessChannel 相同

默认使用左轮参数：
    R = 2.650 Ω，L = 2.173 mH，VBUS = 12.6 V，ARR = 3600
注入幅值固定 ±360 CCR（±1.26 V）。

运行：
    python rl_injection_freq_compare.py
"""

import os

import numpy as np
from scipy.linalg import expm

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))

TS = 50e-6
FS = 1.0 / TS
R_TRUE = 2.650
L_TRUE = 2.173e-3
VBUS = 12.6
ARR = 3600
TAU_F = 100e-6
TAU_Q10 = 1024
INJ = 360
WARM = 400
CL_KP_Q12 = 2844
CL_KI_Q12 = 157
ADC_LSB_A = 1.6113e-3
ADC_MA_PER_LSB = 16113 / 10000.0
L_Q8 = (2173 * 256 + 50) // 100


def cdiv(a, b):
    """C 的整数除法：向 0 截断。"""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


class PID:
    def __init__(self, kp, ki, out_max=ARR, q=12):
        self.kp = kp
        self.ki = ki
        self.q = q
        self.out_max_q = out_max << q
        self.integ = 0

    def compute(self, ref, act):
        e = ref - act
        p = e * self.kp
        i = self.integ + e * self.ki
        u = p + i
        if u > self.out_max_q:
            u = self.out_max_q
            if e > 0:
                i = self.integ
        elif u < -self.out_max_q:
            u = -self.out_max_q
            if e < 0:
                i = self.integ
        if i > self.out_max_q:
            i = self.out_max_q
        elif i < -self.out_max_q:
            i = -self.out_max_q
        self.integ = i
        return u >> self.q


class Plant:
    """RL + 一阶 RC 电流检测，按 20 kHz ZOH 精确离散化。"""

    def __init__(self, R, L):
        A = np.array([[-R / L, 0.0], [1.0 / TAU_F, -1.0 / TAU_F]])
        B = np.array([[1.0 / L], [0.0]])
        M = np.zeros((3, 3))
        M[:2, :2] = A * TS
        M[:2, 2:3] = B * TS
        E = expm(M)
        self.Ad = E[:2, :2]
        self.Bd = E[:2, 2:3]
        self.x = np.zeros(2)

    def step(self, u):
        self.x = self.Ad @ self.x + self.Bd[:, 0] * u
        return self.x.copy()


def adc_mA(y_A, noise_A=0.0, offset_lsb=0):
    """12 bit ADC + 固件 mA 换算，可选把白噪声放在量化之前。"""
    raw = int(round((y_A + noise_A) / ADC_LSB_A)) + 2048 + offset_lsb
    raw = min(max(raw, 0), 4095)
    delta = raw - 2048
    return cdiv(delta * 16113, 10000)


class RId:
    def __init__(self, inj_period, win):
        self.inj_period = inj_period
        self.win = win
        self.phase = 0
        self.warm = 0
        self.fill = 0
        self.y1 = 0
        self.y2 = 0
        self.xprev = 0
        self.ucarry = 0
        self.ubuf = [0] * win
        self.ibuf = [0] * win
        self.filt_q8 = 0
        self.filt_valid = False
        self.r_mohm = -1
        self.ipp = 0
        self.den = 0
        self.raw_blocks = []
        self.filt_blocks = []
        self.float_blocks = []
        self.den_blocks = []
        self.ipp_blocks = []

    def sample(self, act, prev_duty):
        use = self.ucarry
        self.ucarry = prev_duty

        x = 0
        if self.warm >= 2:
            x = self.y1 + ((TAU_Q10 * (act - self.y2) + 512) >> 10)
        self.y2 = self.y1
        self.y1 = act

        if self.warm >= WARM:
            self.ubuf[self.fill] = cdiv(use * 7, 2)
            self.ibuf[self.fill] = (self.xprev + x) >> 1
            self.fill += 1
            if self.fill >= self.win:
                self.process_block()
                self.fill = 0
        if self.warm >= 2:
            self.xprev = x
        if self.warm < WARM:
            self.warm += 1

    def process_block(self):
        su = sum(self.ubuf)
        si = sum(self.ibuf)
        self.ipp = max(self.ibuf) - min(self.ibuf)

        num = 0
        den = 0
        for n in range(1, self.win - 1):
            ip = self.win * self.ibuf[n - 1] - si
            ic = self.win * self.ibuf[n] - si
            inx = self.win * self.ibuf[n + 1] - si
            uc = self.win * self.ubuf[n] - su
            di = inx - ip
            ldi = (L_Q8 * di) >> 8
            num += ic * (uc - ldi)
            den += ic * ic

        self.den = den
        self.den_blocks.append(den)
        self.ipp_blocks.append(self.ipp)
        rm = None
        if den > 100000000:
            rm = cdiv(num * 1000, den)
            if 100 < rm < 20000:
                if not self.filt_valid:
                    self.filt_q8 = rm << 8
                    self.filt_valid = True
                else:
                    self.filt_q8 += cdiv((rm << 8) - self.filt_q8, 8)
                self.r_mohm = min(max((self.filt_q8 + 128) >> 8, 0), 32767)
        self.raw_blocks.append(rm)
        self.filt_blocks.append(self.r_mohm)

        # 同一组 U/I 缓冲用浮点做一次 LS，用来区分“采样/逆滤波”与
        # “固件定点舍入”各自带来的偏差（不参与主估计结果）。
        mean_i = si / self.win
        mean_u = su / self.win
        i_ac = [v - mean_i for v in self.ibuf]
        u_ac = [v - mean_u for v in self.ubuf]
        l_float = (L_Q8 / 256.0) * 2.0 * TS
        f_num = 0.0
        f_den = 0.0
        for n in range(1, self.win - 1):
            di_float = (i_ac[n + 1] - i_ac[n - 1]) / (2.0 * TS)
            f_num += i_ac[n] * (u_ac[n] - l_float * di_float)
            f_den += i_ac[n] * i_ac[n]
        self.float_blocks.append(f_num / f_den * 1000.0
                                 if f_den > 0.0 else np.nan)


def simulate(f_inj, win, duration=0.40, noise_lsb=0.0, seed=0,
             L_est=L_TRUE, offset_lsb=0):
    """返回一个频率/窗口组合的统计数据。"""
    inj_period = int(round(FS / f_inj))
    if abs(inj_period * TS * f_inj - 1.0) > 1e-9:
        raise ValueError("注入频率必须是 20 kHz 的整数分频")

    rng = np.random.default_rng(seed)
    plant = Plant(R_TRUE, L_TRUE)
    pid = PID(CL_KP_Q12, CL_KI_Q12)
    rid = RId(inj_period, win)
    duty = 0

    # L_est 通过替换模块级 L_Q8 实现（g 变量）
    global L_Q8
    l_q8_old = L_Q8
    L_Q8 = int(round(L_est * 1e6 * 256 / 100.0))

    n_steps = int(round(duration / TS))
    i_true = np.empty(n_steps)
    for k in range(n_steps):
        noise = rng.normal(0.0, noise_lsb * ADC_LSB_A) if noise_lsb > 0 else 0.0
        act = adc_mA(plant.x[1], noise, offset_lsb)
        rid.sample(act, duty)

        inj = INJ if rid.phase < inj_period // 2 else -INJ
        rid.phase += 1
        if rid.phase >= inj_period:
            rid.phase = 0

        d = pid.compute(0, act) + inj
        d = min(max(d, -ARR), ARR)
        plant.step(d * (VBUS / ARR))
        duty = d
        i_true[k] = plant.x[0]

    L_Q8 = l_q8_old

    # 丢弃前 20 ms（预热），统计后面的窗口
    n_discard = int(round(0.02 / TS / win))
    raw = np.array([v for v in rid.raw_blocks[n_discard:] if v is not None], dtype=float)
    filt = np.array(rid.filt_blocks[n_discard:], dtype=float)
    flt = np.array([v for v in rid.float_blocks[n_discard:] if np.isfinite(v)])
    den = np.array(rid.den_blocks[n_discard:], dtype=float)
    ipp = np.array(rid.ipp_blocks[n_discard:], dtype=float)

    # 末端 100 ms 的真实电枢电流，算注入基波和 AC 有效值
    tail = i_true[-int(round(0.10 / TS)):]
    tt = np.arange(len(tail)) * TS
    ac = tail - tail.mean()
    rms = np.sqrt(np.mean(ac ** 2))
    w = 2 * np.pi * f_inj
    a_cos = 2.0 * np.mean(ac * np.cos(w * tt))
    b_sin = 2.0 * np.mean(ac * np.sin(w * tt))
    i_fund_rms = np.hypot(a_cos, b_sin) / np.sqrt(2)

    return {
        "f_inj": f_inj,
        "win": win,
        "win_ms": win * TS * 1e3,
        "rm_mean": np.mean(raw) if len(raw) else np.nan,
        "rm_std": np.std(raw) if len(raw) else np.nan,
        "r_float_mean": np.mean(flt) if len(flt) else np.nan,
        "r_filt": filt[-1] if len(filt) else np.nan,
        "ipp_mean": np.mean(ipp) if len(ipp) else np.nan,
        "den_mean": np.mean(den) if len(den) else np.nan,
        "i_rms": rms,
        "i_fund_rms": i_fund_rms,
        "n_raw": len(raw),
        "n_filt": len(filt),
    }


def print_theory():
    print("=" * 88)
    print("理论量（L=%.3f mH，Ts=50 us，RC tau=100 us，20 kHz ZOH）" % (L_TRUE * 1e3))
    print("%-8s | %-10s | %-10s | %-10s | %-10s | %-10s"
          % ("f_inj", "XL/ohm", "|Z|/ohm", "R/|Z|", "RC |H|", "ZOH phase"))
    for f in (500.0, 1000.0):
        w = 2 * np.pi * f
        z = np.hypot(R_TRUE, w * L_TRUE)
        h_rc = 1.0 / np.hypot(1.0, w * TAU_F)
        zoh_deg = -np.degrees(w * TS / 2.0)
        print("%-8.0f | %-10.3f | %-10.3f | %-10.3f | %-10.3f | %-9.2f°"
              % (f, w * L_TRUE, z, R_TRUE / z, h_rc, zoh_deg))


def print_rows(rows, title):
    print("\n" + title)
    print("%-7s %-6s %-8s %-8s %-8s %-9s %-8s %-8s %-8s %-8s"
          % ("f/Hz", "win/ms", "R_raw", "±std", "R_filt", "err", "Ipp/mA",
             "I1_rms", "Iac_rms", "Den"))
    print("-" * 104)
    for r in rows:
        err = (r["r_filt"] / (R_TRUE * 1000) - 1) * 100
        print("%-7.0f %-6.1f %-8.1f %-8.1f %-8.1f %+7.2f%% %-8.0f %-8.1f %-8.1f %-8.3g"
              % (r["f_inj"], r["win_ms"], r["rm_mean"], r["rm_std"], r["r_filt"],
                 err, r["ipp_mean"], r["i_fund_rms"] * 1e3, r["i_rms"] * 1e3,
                 r["den_mean"]))


def make_fig(results, out):
    fig, ax = plt.subplots(1, 2, figsize=(12.5, 4.5))
    colors = {(500.0, 40): "#1f77b4", (1000.0, 40): "#d62728",
              (1000.0, 20): "#2ca02c"}
    for key, rows in results.items():
        if key == (1000.0, 20):
            continue
        label = "%g Hz, %.0f ms窗" % (key[0], key[1] * TS * 1e3)
        color = colors.get(key, "k")
        x = np.arange(len(rows))
        ax[0].plot(x, rows, "o-", ms=2, lw=1.0, color=color, label=label)
    ax[0].axhline(R_TRUE * 1000, color="k", ls="--", lw=1.2, label="真 R")
    ax[0].set_xlabel("窗口序号")
    ax[0].set_ylabel("R / mΩ")
    ax[0].set_title("(a) 每窗口 R（稳定性）")
    ax[0].grid(alpha=0.3)
    ax[0].legend(fontsize=7)
    ax[0].text(0.02, 0.06, "1000 Hz / 1 ms：Den 低于 1e8，无有效输出",
               transform=ax[0].transAxes, fontsize=8, color="#2ca02c")

    names = []
    vals = []
    for key, rows in results.items():
        names.append("%g Hz\n%.0f ms" % (key[0], key[1] * TS * 1e3))
        vals.append(max(rows[-1], 0.0))
    ax[1].bar(np.arange(len(vals)), vals, color="#7f7f7f")
    ax[1].axhline(R_TRUE * 1000, color="k", ls="--", lw=1.2)
    ax[1].set_ylim(0, 3000)
    ax[1].set_xticks(np.arange(len(vals)))
    ax[1].set_xticklabels(names, fontsize=8)
    ax[1].set_ylabel("末端滤波 R / mΩ")
    ax[1].set_title("(b) 末端滤波 R（虚线为真值 2650 mΩ）")
    ax[1].grid(axis="y", alpha=0.3)
    ax[1].text(2, 150, "无输出", ha="center", fontsize=8, color="#2ca02c")
    fig.tight_layout()
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)


def main():
    print_theory()

    cases = [
        (500.0, 40),   # 当前：500 Hz，2 ms 窗
        (1000.0, 40),  # 只改频率，保留 2 ms 窗（窗内两周）
        (1000.0, 20),  # 频率和窗一起改：1 kHz，1 ms 窗（窗内一周）
    ]
    rows = []
    hist = {}
    for f, win in cases:
        r = simulate(f, win, duration=0.50)
        rows.append(r)
        # 再跑一次，保留逐窗口轨迹用于绘图
        # 直接重算需要拿到 filtr 数组，这里通过少量重跑取末端 100 个点
        # 简化：保存末端 100 个点的滤波值
        # 复用 simulate 的结果不会保留轨迹，下面另写一个轻量函数
        hist[(f, win)] = simulate_trace(f, win, duration=0.50)

    print_rows(rows, "无额外传感器噪声（仅 ADC 量化）")
    print("\n同一缓冲的浮点 LS 交叉核对（只看采样/逆滤波，不含定点 LS 舍入）：")
    for r in rows:
        print("  %4.0f Hz / %3.0f ms : 浮点 raw R = %7.1f mΩ（真值 2650），"
              "固件定点 raw = %7.1f mΩ"
              % (r["f_inj"], r["win_ms"], r["r_float_mean"], r["rm_mean"]))
    make_fig(hist, os.path.join(HERE, "fig_inj_freq_compare.png"))

    # L 估计偏 5% 的敏感性：1000 Hz 的 L 项更大，应该更敏感
    rows_l = []
    for f, win in cases:
        rows_l.append(simulate(f, win, duration=0.50, L_est=L_TRUE * 1.05))
    print_rows(rows_l, "L 估计偏高 5%")

    # 加 0.3 LSB 白噪声 + 8 个随机种子，看随机化后的稳定性
    print("\n加 0.3 LSB 白噪声，8 个随机种子的末端滤波 R：")
    print("%-7s %-6s %-10s %-10s %-10s"
          % ("f/Hz", "win/ms", "mean/mΩ", "std/mΩ", "max|err|"))
    for f, win in cases:
        vals = []
        for seed in range(8):
            r = simulate(f, win, duration=0.50, noise_lsb=0.3, seed=seed)
            vals.append(r["r_filt"])
        vals = np.array(vals)
        err = np.max(np.abs(vals / (R_TRUE * 1000) - 1)) * 100
        print("%-7.0f %-6.1f %-10.1f %-10.1f %-9.2f%%"
              % (f, win * TS * 1e3, vals.mean(), vals.std(), err))

    out = os.path.join(HERE, "fig_inj_freq_compare.png")
    print("\nsaved:", out)


def simulate_trace(f_inj, win, duration=0.50):
    """只重跑一次并返回末端 100 个滤波 R 值，供绘图。"""
    # 复用 simulate 的主体逻辑，直接复制最小实现
    inj_period = int(round(FS / f_inj))
    plant = Plant(R_TRUE, L_TRUE)
    pid = PID(CL_KP_Q12, CL_KI_Q12)
    rid = RId(inj_period, win)
    duty = 0
    n_steps = int(round(duration / TS))
    for _ in range(n_steps):
        act = adc_mA(plant.x[1])
        rid.sample(act, duty)
        inj = INJ if rid.phase < inj_period // 2 else -INJ
        rid.phase += 1
        if rid.phase >= inj_period:
            rid.phase = 0
        d = pid.compute(0, act) + inj
        d = min(max(d, -ARR), ARR)
        plant.step(d * (VBUS / ARR))
        duty = d
    return np.array(rid.filt_blocks[-100:], dtype=float)


if __name__ == "__main__":
    main()
