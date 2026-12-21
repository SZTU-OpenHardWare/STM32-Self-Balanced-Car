# -*- coding: utf-8 -*-
"""
D=0.0 工况：用电流采样值及其差分逐点推算 R，并做 500 Hz 周期平均
=====================================================================
估计式（u_k 为第 k 个 50 us 载波周期内的平均电压）：
    R[k] = (u_k - L*(i[k+1]-i[k])/Ts) / i_avg[k]

分母三种取法：
    fwd  : i_avg = i[k]            （前向差分，用区间起点电流）
    bwd  : i_avg = i[k+1]          （后向差分，等价于用区间终点电流，因果实现）
    trap : i_avg = (i[k]+i[k+1])/2 （梯形积分，与 RL 积分式最一致）

数据三种来源：
    raw   : 20 kHz 采样的原始电流（未滤波、未量化）
    filt  : RC 滤波后的采样
    quant : RC + 1 LSB + ZOH 后实际 ADC 数据

运行：
    python rl_r_estimation.py
输出：
    fig_r_est.png
    stdout 表格
"""

import os
import runpy
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    # 用同一个仿真脚本跑 D=0.0 工况
    sys.argv = [os.path.join(HERE, "rl_pwm_bipolar_sim.py"), "0.0"]
    g = runpy.run_path(os.path.join(HERE, "rl_pwm_bipolar_sim.py"))

    ks = g["ks"]
    i = g["i"]
    i_f = g["i_f"]
    i_q = g["i_q"]
    u = g["u"]
    N_PWM = g["N_PWM"]
    RA0 = g["RA0"]
    L = g["L"]
    Ts = g["T_PWM"]
    T_END = g["T_END"]
    R_hist = np.asarray(g["R_hist"])

    i_raw = i[ks]
    i_fs = i_f[ks]
    u_mean = u.reshape(-1, N_PWM).mean(axis=1)
    # 每个 50 us 周期区间 [k, k+1) 实际使用的 R
    R_period = np.concatenate([[RA0], R_hist[:-1]])
    n_int = len(u_mean) - 1

    def est(x, mode):
        d = np.diff(x) / Ts
        num = u_mean[:-1] - L * d
        if mode == "fwd":
            den = x[:-1]
        elif mode == "bwd":
            den = x[1:]
        else:
            den = 0.5 * (x[1:] + x[:-1])
        return num / den

    methods = {
        "raw_fwd": est(i_raw, "fwd"),
        "raw_bwd": est(i_raw, "bwd"),
        "raw_trap": est(i_raw, "trap"),
        "filt_fwd": est(i_fs, "fwd"),
        "filt_bwd": est(i_fs, "bwd"),
        "filt_trap": est(i_fs, "trap"),
        "quant_fwd": est(i_q, "fwd"),
        "quant_bwd": est(i_q, "bwd"),
        "quant_trap": est(i_q, "trap"),
    }

    # 最后 2 ms（58-60 ms，一个 500 Hz 周期）
    k0, k1 = 1160, 1199
    R_true_last = R_period[k0:k1]
    true_last = R_true_last.mean()

    # 30 个 500 Hz 周期的平均
    n_per = 30
    per_true = np.empty(n_per)
    per_mean = {name: np.empty(n_per) for name in methods}
    for p in range(n_per):
        a = p * 40
        b = (p + 1) * 40 - 1
        per_true[p] = R_period[a:b].mean()
        for name, R in methods.items():
            per_mean[name][p] = np.nanmean(R[a:b])

    print("=" * 78)
    print("D=0.0, R_true(58-60ms) = %.4f ohm" % true_last)
    print("%-10s | %-22s | %-24s | %-20s"
          % ("method", "last-period point MAE/RMSE", "last-period mean / err",
             "30-period bias (mean%)"))
    print("-" * 78)
    for name, R in methods.items():
        seg = R[k0:k1]
        mae = np.mean(np.abs(seg - R_true_last))
        rmse = np.sqrt(np.mean((seg - R_true_last) ** 2))
        m = np.nanmean(seg)
        err = per_mean[name] - per_true
        print("%-10s | %7.3f / %7.3f ohm  | %8.4f ohm (%+6.2f%%) | %+8.4f (%+7.2f%%)"
              % (name, mae, rmse, m, (m - true_last) / true_last * 100,
                 np.mean(err), np.mean(err / per_true * 100)))

    # ------------------------------------------------------------------
    # 图
    # ------------------------------------------------------------------
    fig, axs = plt.subplots(3, 1, figsize=(12.5, 9.5))
    fig.subplots_adjust(hspace=0.42, left=0.09, right=0.97, top=0.94, bottom=0.07)

    # (a) 最后一周期的原始电流
    tt = g["t"][ks] * 1e3
    ax = axs[0]
    ax.plot(tt[k0:k1 + 1], i_raw[k0:k1 + 1] * 1e3, lw=1.0, color="#2c3e50",
            label="原始电流采样")
    ax.plot(tt[k0:k1 + 1], i_fs[k0:k1 + 1] * 1e3, lw=1.2, color="#c0392b",
            label="RC 滤波后")
    ax.axhline(0, color="0.6", lw=0.8)
    ax.set_xlim(58, 60)
    ax.set_xlabel("时间 (ms)")
    ax.set_ylabel("电流 (mA)")
    ax.set_title("(a) 58–60 ms 一个 500 Hz 周期内的电流采样（过零点附近会放大 R 误差）")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    # (b) 逐点 R（最后周期）
    ax = axs[1]
    ax.plot(tt[k0:k1], methods["raw_bwd"][k0:k1], "o-", ms=3, lw=1.0,
            color="#1f77b4", label="原始 · 后向差分")
    ax.plot(tt[k0:k1], methods["filt_bwd"][k0:k1], ".-", ms=2, lw=1.0,
            color="#c0392b", label="滤波后 · 后向差分")
    ax.plot(tt[k0:k1], methods["quant_bwd"][k0:k1], ".", ms=2, lw=0,
            color="#9467bd", label="ADC 量化后 · 后向差分")
    ax.axhline(true_last, color="k", lw=1.2, ls="--", label="真实 R")
    ax.set_xlim(58, 60)
    ax.set_ylim(1.2, 3.0)
    ax.set_xlabel("时间 (ms)")
    ax.set_ylabel("R 估计 (Ω)")
    ax.set_title("(b) 逐点 R：过零点附近发散（raw_fwd 尖峰 16.7 Ω 未画出）")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", ncol=2, fontsize=7.5)

    # (c) 每周期平均
    ax = axs[2]
    tp = (np.arange(n_per) + 0.5) * 2.0
    ax.plot(tp, per_true, "k--", lw=1.5, label="真实 R（周期平均）")
    for name, color, label in [
        ("raw_bwd", "#1f77b4", "原始 · 后向差分"),
        ("raw_trap", "#2ca02c", "原始 · 梯形平均"),
        ("filt_bwd", "#c0392b", "滤波后 · 后向差分"),
        ("quant_bwd", "#9467bd", "ADC 量化后 · 后向差分"),
    ]:
        ax.plot(tp, per_mean[name], "o-", ms=3, lw=1.0, color=color, label=label)
    ax.set_xlim(0, T_END * 1e3)
    ax.set_ylim(1.2, 2.8)
    ax.set_xlabel("时间 (ms)")
    ax.set_ylabel("周期平均 R (Ω)")
    ax.set_title("(c) 每 2 ms 周期平均的 R 估计（D=0.0，温漂 R: 2.15→2.38 Ω）")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right", ncol=2, fontsize=7.5)
    ax.annotate("个别周期 0 点落在采样点上\n周期平均离群",
                xy=(tp[9], 1.2), xytext=(24, 1.30),
                fontsize=8, arrowprops=dict(arrowstyle="->", color="0.3"))

    out = os.path.join(HERE, "fig_r_est.png")
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)
    print("saved:", out)


if __name__ == "__main__":
    main()
