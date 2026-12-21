# -*- coding: utf-8 -*-
"""
CNT=500 采样（中点）、RC 滤波、量化、ZOH 之后，
用逆滤波 (1 + tau*s) 尝试复原电流，再做后向差分 + 500 Hz 周期平均算 R
==========================================================================
对比：
  raw_bwd    : 20 kHz 原始电流采样（中点）直接后向差分
  quant_bwd  : RC + 量化 + ZOH 后的 ADC 数据，直接后向差分
  comp_bwd   : ADC 数据先过逆滤波 (1+tau*s)，再后向差分
  compf_bwd  : 未量化的 RC 滤波数据先过逆滤波，再后向差分（隔离量化影响）

运行：python rl_inverse_comp.py
输出：fig_r_inverse.png + 表格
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
    sys.argv = [os.path.join(HERE, "rl_pwm_bipolar_sim.py"), "0.0"]
    g = runpy.run_path(os.path.join(HERE, "rl_pwm_bipolar_sim.py"))

    i = g["i"]
    i_f = g["i_f"]
    u = g["u"]
    N = len(i)
    N_PWM = g["N_PWM"]
    Ts = g["T_PWM"]
    L = g["L"]
    RA0 = g["RA0"]
    LSB = g["LSB"]
    TAU_F = g["TAU_F"]
    R_hist = np.asarray(g["R_hist"])
    R_period = np.concatenate([[RA0], R_hist])

    # ---- 中点采样：CNT=500（每个 50 us 周期第 250 个 0.1 us 步） ----
    ks = np.arange(N_PWM // 2, N, N_PWM)
    i_raw = i[ks]
    y_f = i_f[ks]
    y_q = np.floor(y_f / LSB + 0.5) * LSB

    # 采样点到采样点之间的实际平均电压（跨越 500 Hz 跳变时不再是 ±1.26）
    u_int = np.empty(len(ks) - 1)
    for k in range(len(ks) - 1):
        u_int[k] = u[ks[k]:ks[k] + N_PWM].mean()

    # ---- 逆滤波 (1 + tau*s)，后向差分离散化 ----
    K = TAU_F / Ts                      # tau/Ts = 2.0014
    def inv_filter(y):
        x = np.empty_like(y)
        x[0] = y[0]
        x[1:] = y[1:] + K * (y[1:] - y[:-1])
        return x

    x_comp_q = inv_filter(y_q)
    x_comp_f = inv_filter(y_f)

    # 中心差分逆滤波（非因果，离线/延迟一拍可用；500 Hz 增益/相位更接近理想 1+τs）
    def inv_central(y):
        x = y.copy()
        x[1:-1] = y[1:-1] + 0.5 * K * (y[2:] - y[:-2])
        return x

    x_comp_c = inv_central(y_q)
    x_comp_cf = inv_central(y_f)

    # ---- 后向差分估计 R ----
    def bwd(x):
        return (u_int - L * np.diff(x) / Ts) / x[1:]

    est = {
        "raw_bwd": bwd(i_raw),
        "quant_bwd": bwd(y_q),
        "comp_bwd": bwd(x_comp_q),
        "compf_bwd": bwd(x_comp_f),
        "compc_bwd": bwd(x_comp_c),
        "compcf_bwd": bwd(x_comp_cf),
    }
    # 估计值 j 对应采样点 k=j+1，真值取该采样点所在 PWM 周期的 R
    R_true = R_period[1:]
    den_of = {
        "raw_bwd": i_raw[1:],
        "quant_bwd": y_q[1:],
        "comp_bwd": x_comp_q[1:],
        "compf_bwd": x_comp_f[1:],
        "compc_bwd": x_comp_c[1:],
        "compcf_bwd": x_comp_cf[1:],
    }

    def period_means(name, imin):
        R = est[name]
        ok = np.abs(den_of[name]) > imin
        pm = np.empty(30)
        for p in range(30):
            j0 = 40 * p
            j1 = 40 * p + 39
            s = ok[j0:j1]
            pm[p] = np.mean(R[j0:j1][s]) if s.any() else np.nan
        return pm

    true_last = R_true[1160:1199].mean()
    per_true = np.array([R_true[40 * p:40 * p + 39].mean() for p in range(30)])
    print("=" * 80)
    print("CNT=500 中点采样, D=0.0, R_true(last) = %.4f ohm" % true_last)
    print("剔除 |i| < IMIN 的采样点后再做后向差分")
    print("%-11s %-6s | %-18s | %-20s | %-12s"
          % ("method", "IMIN", "last mean (err%)", "30per bias% / med%", "30per max%"))
    print("-" * 80)
    for imin in (0.02, 0.05, 0.10):
        for name, R in est.items():
            ok = np.abs(den_of[name]) > imin
            seg = R[1160:1199][ok[1160:1199]]
            pm = period_means(name, imin)
            rel = (pm - per_true) / per_true * 100
            print("%-11s %-6.2f | %7.4f (%+6.2f%%) | %+7.2f / %6.2f | %+8.2f"
                  % (name, imin, np.mean(seg), (np.mean(seg) - true_last) / true_last * 100,
                     np.nanmean(rel), np.nanmedian(np.abs(rel)),
                     np.nanmax(np.abs(rel))))
            if abs(imin - 0.05) < 1e-9:
                r2 = rel[1:]
                print("%-11s %-6s | %-18s | %+7.2f / %6.2f | %+8.2f  (skip first)"
                      % (name, "", "", np.nanmean(r2), np.nanmedian(np.abs(r2)),
                         np.nanmax(np.abs(r2))))
        print("-" * 80)

    # 复原误差（相对原始电流）
    seg = slice(ks[0], ks[-1] + 1)
    # 在采样点上比较
    print("-" * 80)
    print("复原误差（采样点，全程）:")
    print("  comp_f - raw RMS = %.2f mA, max = %.2f mA"
          % (np.sqrt(np.mean((x_comp_f - i_raw) ** 2)) * 1e3,
             np.max(np.abs(x_comp_f - i_raw)) * 1e3))
    print("  comp_q - raw RMS = %.2f mA, max = %.2f mA"
          % (np.sqrt(np.mean((x_comp_q - i_raw) ** 2)) * 1e3,
             np.max(np.abs(x_comp_q - i_raw)) * 1e3))
    print("  comp_q - comp_f RMS = %.2f mA"
          % (np.sqrt(np.mean((x_comp_q - x_comp_f) ** 2)) * 1e3))
    print("  compc_q - compc_f RMS = %.2f mA"
          % (np.sqrt(np.mean((x_comp_c - x_comp_cf) ** 2)) * 1e3))
    print("  compc_f - raw RMS = %.2f mA, max = %.2f mA"
          % (np.sqrt(np.mean((x_comp_cf - i_raw) ** 2)) * 1e3,
             np.max(np.abs(x_comp_cf - i_raw)) * 1e3))
    print("  compc_q - raw RMS = %.2f mA, max = %.2f mA"
          % (np.sqrt(np.mean((x_comp_c - i_raw) ** 2)) * 1e3,
             np.max(np.abs(x_comp_c - i_raw)) * 1e3))

    # ------------------------------------------------------------------
    # 图
    # ------------------------------------------------------------------
    tt = g["t"][ks] * 1e3
    fig, axs = plt.subplots(3, 1, figsize=(12.5, 9.6))
    fig.subplots_adjust(hspace=0.42, left=0.09, right=0.97, top=0.94, bottom=0.07)

    # (a) 一个周期：原始 / 滤波 / 逆滤波后
    M = (tt >= 58) & (tt <= 60)
    ax = axs[0]
    ax.plot(tt[M], i_raw[M] * 1e3, lw=1.0, color="#2c3e50", label="原始电流（中点采样）")
    ax.plot(tt[M], y_f[M] * 1e3, lw=1.0, color="#c0392b", label="RC 滤波后")
    ax.plot(tt[M], x_comp_q[M] * 1e3, lw=0.8, color="#2ca02c", alpha=0.8,
            label="逆滤波 (1+τs) 后（量化数据）")
    ax.plot(tt[M], x_comp_c[M] * 1e3, lw=1.0, color="#e67e22", ls="--",
            label="中心差分逆滤波")
    ax.set_xlim(58, 60)
    ax.set_xlabel("时间 (ms)")
    ax.set_ylabel("电流 (mA)")
    ax.set_title("(a) CNT=500 中点采样：逆滤波恢复 500 Hz 波形，但放大了 20 kHz/量化噪声")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    # (b) 逐点 R 最后周期
    ax = axs[1]
    for name, color, label in [
        ("raw_bwd", "#2c3e50", "原始 · 后向"),
        ("quant_bwd", "#c0392b", "量化后 · 后向"),
        ("comp_bwd", "#2ca02c", "量化 + 逆滤波 · 后向"),
    ]:
        R = est[name].copy()
        R[np.abs(den_of[name]) <= 0.05] = np.nan
        ax.plot(tt[1:], R, lw=0.8, color=color, label=label)
    ax.plot(tt[1:], R_true, "k--", lw=1.2, label="真实 R")
    ax.set_xlim(58, 60)
    ax.set_ylim(1.2, 3.2)
    ax.set_xlabel("时间 (ms)")
    ax.set_ylabel("R (Ω)")
    ax.set_title("(b) 逐点 R（剔除 |i|<0.05 A 的过零点样本）")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", ncol=2, fontsize=7.5)

    # (c) 周期平均
    ax = axs[2]
    n_per = 30
    per_true = np.array([R_true[40 * p:40 * p + 39].mean() for p in range(n_per)])
    tp = (np.arange(n_per) + 0.5) * 2.0
    ax.plot(tp, per_true, "k--", lw=1.5, label="真实 R（周期平均）")
    for name, color, label in [
        ("raw_bwd", "#2c3e50", "原始 · 后向"),
        ("quant_bwd", "#c0392b", "量化后 · 后向"),
        ("comp_bwd", "#2ca02c", "量化 + 后向逆滤波 · 后向"),
        ("compc_bwd", "#e67e22", "量化 + 中心逆滤波 · 后向"),
    ]:
        ax.plot(tp, period_means(name, 0.05), "o-", ms=3, lw=1.0, color=color, label=label)
    ax.set_xlim(0, 60)
    ax.set_ylim(1.2, 2.8)
    ax.set_xlabel("时间 (ms)")
    ax.set_ylabel("周期平均 R (Ω)")
    ax.set_title("(c) 每个 2 ms 周期平均 R（剔除 |i|<0.05 A）")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right", ncol=2, fontsize=7.5)

    out = os.path.join(HERE, "fig_r_inverse.png")
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)
    print("saved:", out)


if __name__ == "__main__":
    main()
