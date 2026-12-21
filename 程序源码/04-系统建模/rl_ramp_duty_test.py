# -*- coding: utf-8 -*-
"""
斜坡占空比 D: 0.2 -> 0.6 (0.1 s)，500 Hz 注入 ±1.26 V
比较两种交流分量提取方法：
  1) 500 Hz 同步周期平均扣除（2 ms moving average subtraction）
  2) 500 Hz 带通（2 阶 Butterworth，400-600 Hz）
再用 500 Hz 交流分量做 RL 最小二乘：u_ac = R*i_ac + L*di_ac/dt

三种反电动势工况：
  E=0（纯 RL）
  E=1.5 V 恒定
  E 随转速斜坡：1000 -> 3000 rpm（Ce=0.000905 V/rpm）
真实 R=2.15 Ω，L=1.254 mH。
运行：python rl_ramp_duty_test.py
输出：fig_ramp_duty.png
"""

import os
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.signal import butter, sosfilt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))

VBUS = 12.6
R_TRUE = 2.15
L = 1.254e-3
F_PWM = 20e3
ARR = 999
CNT = ARR + 1
T_PWM = 1.0 / F_PWM
F_INJ = 500.0
T_INJ = 1.0 / F_INJ
DT = 0.1e-6
T_END = 0.12
N = int(round(T_END / DT))
N_PWM = int(round(T_PWM / DT))
N_INJ = int(round(T_INJ / DT))
CE = 0.000905  # V/rpm
TAU_F = 1.0 / (2.0 * np.pi * 1590.0)  # 1.59 kHz RC 电流滤波

# ---- 时间、占空比、500 Hz 方波 ----
t = np.arange(N) * DT
kk = np.arange(N)
sq = np.where((kk % N_INJ) < N_INJ // 2, 1.0, -1.0)

D = np.where(t <= 0.1, 0.2 + 4.0 * t, 0.6)  # 0.2 -> 0.6 over 0.1s
ccr = D * ARR + 100.0 * sq                   # 注入幅度 ±100 counts = ±10% = ±1.26 V
cnt = ((kk % N_PWM) * CNT) // N_PWM
u_bridge = VBUS * (cnt < ccr)                # 符号-幅值，D>0.1 时 CCR 恒正

# ---- 三种反电动势 ----
E_cases = {
    "E=0": np.zeros(N),
    "E=1.5V": np.full(N, 1.5),
    "E_ramp": CE * np.where(t <= 0.1, 1000.0 + 2000.0 * t / 0.1, 3000.0),
}

# ---- 采样点：CNT=500（周期中点） ----
ks = np.arange(N_PWM // 2, N - 1, N_PWM)
i_samples = {}
u_samples = VBUS * ccr[ks] / CNT      # 50us 区间平均电压（命令值）
t_s = t[ks]

# ---- 求解 RL（实际 20 kHz PWM + 1.59 kHz RC 电流滤波）----
a = np.exp(-R_TRUE * DT / L)
b = (1.0 - a) / R_TRUE
af = DT / TAU_F

for name, E in E_cases.items():
    i = np.zeros(N)
    i_f = np.zeros(N)
    ik = 0.0
    ifk = 0.0
    for k in range(N - 1):
        ik = a * ik + b * (u_bridge[k] - E[k])
        i[k + 1] = ik
        ifk += af * (ik - ifk)
        i_f[k + 1] = ifk
    # 采样后再做中心差分 RC 逆滤波 1+tau*s
    y = i_f[ks]
    x = y.copy()
    K = TAU_F / T_PWM
    x[1:-1] = y[1:-1] + 0.5 * K * (y[2:] - y[:-2])
    i_samples[name] = x

# ---- 同时算一组"平均模型"参考（不含 20 kHz PWM 与 RC）----
u_avg = VBUS * ccr / CNT
i_avg_samples = {}
for name, E in E_cases.items():
    i = np.zeros(N)
    ik = 0.0
    for k in range(N - 1):
        ik = a * ik + b * (u_avg[k] - E[k])
        i[k + 1] = ik
    i_avg_samples[name] = i[ks]

# ---- 提取方法 ----
def moving_avg(x, n):
    """因果 n 点移动平均，前 n-1 点按已有点平均"""
    out = np.empty_like(x)
    cs = np.cumsum(np.insert(x, 0, 0.0))
    for k in range(len(x)):
        j0 = max(0, k - n + 1)
        out[k] = (cs[k + 1] - cs[j0]) / (k + 1 - j0)
    return out

def ls_R(u, i, L, Ts):
    """滑动 40 点（2 ms）最小二乘：u = R*i + L*di/dt"""
    di = np.gradient(i, Ts)
    R = np.full(len(i), np.nan)
    n = 40
    for k in range(n - 1, len(i)):
        sl = slice(k - n + 1, k + 1)
        ii = i[sl]
        uu = u[sl]
        dd = di[sl]
        den = np.sum(ii * ii)
        if den > 1e-12:
            R[k] = np.sum(ii * (uu - L * dd)) / den
    return R

sos = butter(2, [400.0, 600.0], btype="bandpass", fs=F_PWM, output="sos")

results = {}
for name in E_cases:
    i_s = i_samples[name]
    u_s = u_samples
    # 1) 同步 2ms 平均扣除
    u_ac1 = u_s - moving_avg(u_s, 40)
    i_ac1 = i_s - moving_avg(i_s, 40)
    R1 = ls_R(u_ac1, i_ac1, L, T_PWM)
    # 2) 500 Hz 带通
    u_bp = sosfilt(sos, u_s)
    i_bp = sosfilt(sos, i_s)
    R2 = ls_R(u_bp, i_bp, L, T_PWM)
    results[name] = (R1, R2)

# 平均模型参考：不含 20 kHz PWM 与 RC
results_avg = {}
for name in E_cases:
    i_s = i_avg_samples[name]
    u_s = u_samples
    u_ac1 = u_s - moving_avg(u_s, 40)
    i_ac1 = i_s - moving_avg(i_s, 40)
    R1 = ls_R(u_ac1, i_ac1, L, T_PWM)
    u_bp = sosfilt(sos, u_s)
    i_bp = sosfilt(sos, i_s)
    R2 = ls_R(u_bp, i_bp, L, T_PWM)
    results_avg[name] = (R1, R2)

# ---- 统计：ramp 区间 0.02-0.10 s，避开初始瞬态 ----
m = (t_s >= 0.02) & (t_s <= 0.10)
print("=" * 78)
print("斜坡 D: 0.2 -> 0.6 / 0.1s, 注入 ±1.26 V, 真 R = %.3f ohm" % R_TRUE)
print("统计区间 t = 0.02~0.10 s")
print("实际 PWM + 1.59 kHz RC + 中心逆滤波：")
print("%-10s | %-22s | %-22s" % ("E case", "同步2ms平均扣除", "500Hz带通"))
print("-" * 78)
for name, (R1, R2) in results.items():
    r1 = R1[m]
    r2 = R2[m]
    print("%-10s | mean %6.3f, maxerr %6.2f%% | mean %6.3f, maxerr %6.2f%%"
          % (name, np.nanmean(r1), np.nanmax(np.abs(r1 - R_TRUE) / R_TRUE * 100),
             np.nanmean(r2), np.nanmax(np.abs(r2 - R_TRUE) / R_TRUE * 100)))
print()
print("平均模型参考（不含 20 kHz PWM / RC）：")
print("%-10s | %-22s | %-22s" % ("E case", "同步2ms平均扣除", "500Hz带通"))
print("-" * 78)
for name, (R1, R2) in results_avg.items():
    r1 = R1[m]
    r2 = R2[m]
    print("%-10s | mean %6.3f, maxerr %6.2f%% | mean %6.3f, maxerr %6.2f%%"
          % (name, np.nanmean(r1), np.nanmax(np.abs(r1 - R_TRUE) / R_TRUE * 100),
             np.nanmean(r2), np.nanmax(np.abs(r2 - R_TRUE) / R_TRUE * 100)))

# ---- 图 ----
fig, axs = plt.subplots(3, 1, figsize=(12.5, 10.0))
fig.subplots_adjust(hspace=0.42, left=0.08, right=0.97, top=0.94, bottom=0.07)

ax = axs[0]
ax.plot(t_s * 1e3, D[ks] * 100, color="#2c3e50", lw=1.4, label="D (%)")
for name, E in E_cases.items():
    ax.plot(t_s * 1e3, E[ks], lw=1.0, label=name)
ax.set_xlim(0, 120)
ax.set_xlabel("时间 (ms)")
ax.set_ylabel("D (%) / E (V)")
ax.set_title("(a) 斜坡占空比与三种反电动势工况")
ax.grid(alpha=0.3)
ax.legend(loc="upper right", fontsize=8, ncol=2)

ax = axs[1]
for name, (R1, R2) in results.items():
    ax.plot(t_s * 1e3, R1, lw=0.8, alpha=0.8, label=name + " · 同步平均")
ax.axhline(R_TRUE, color="k", ls="--", lw=1.2, label="真 R")
ax.set_xlim(0, 120)
ax.set_ylim(1.5, 4.0)
ax.set_xlabel("时间 (ms)")
ax.set_ylabel("R (Ω)")
ax.set_title("(b) 同步 2 ms 平均扣除（实际 PWM + 1.59 kHz RC + 中心逆滤波）")
ax.grid(alpha=0.3)
ax.legend(loc="upper right", fontsize=7, ncol=2)

ax = axs[2]
for name, (R1, R2) in results.items():
    ax.plot(t_s * 1e3, R2, lw=0.8, alpha=0.8, label=name + " · 带通")
ax.axhline(R_TRUE, color="k", ls="--", lw=1.2, label="真 R")
ax.set_xlim(0, 120)
ax.set_ylim(1.5, 2.8)
ax.set_xlabel("时间 (ms)")
ax.set_ylabel("R (Ω)")
ax.set_title("(c) 500 Hz 带通（实际 PWM + 1.59 kHz RC + 中心逆滤波）")
ax.grid(alpha=0.3)
ax.legend(loc="upper right", fontsize=7, ncol=2)

out = os.path.join(HERE, "fig_ramp_duty.png")
fig.savefig(out, dpi=140, bbox_inches="tight")
plt.close(fig)
print("saved:", out)
