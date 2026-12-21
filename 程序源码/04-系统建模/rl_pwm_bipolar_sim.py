# -*- coding: utf-8 -*-
"""
一阶 RL（无反电动势）+ 方波注入 + 一阶 RC 电流滤波 仿真
=====================================================================
驱动（符号-幅值 H 桥）
    CCR >= 0 : 计数器 CNT < CCR 时输出 +VBUS，否则 0
    CCR <  0 : 取 |CCR| 与计数器 CNT 比较，CNT < |CCR| 时输出 -VBUS，否则 0
    载波 20 kHz 锯齿，ARR=999（1000 计数/周期 = 50 us）
    调制 CCR = D*ARR + 100*square(2*pi*500*t)
        D=0.0 -> CCR=±100，电压 ±1.26 V（双极，零均值）
        D=0.5 -> CCR=399.5~599.5，全程 >0，电压 +5.03~+7.55 V（不反转）

对象
    L di/dt = u - R(T)*i
    R(T) = Ra0*[1 + alpha*(T-25)]
    热模型（演示用，时间常数刻意取短）：
        Cth dT/dt = i^2 R - (T-25)/Rth,  tau=Rth*Cth=30 ms
        Rth 按初始功率自动缩放，使初始稳态温升约 DT_MAX=25 C

滤波与采样
    一阶 RC，fc=1.59 kHz，tau=1/(2*pi*fc)=100.1 us
    ADC：20 kHz 采样（与载波同步）→ 1 LSB=1.611 mA 量化 → 50 us ZOH

运行
    python rl_pwm_bipolar_sim.py
输出
    fig_rl_pwm_sim.png   原始/滤波/温漂
    fig_rl_adc.png       量化 + ZOH 后的测得电流
"""

import math
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))

# =============================================================================
# 1. 参数
# =============================================================================
VBUS = 12.6            # 母线电压 V
RA0 = 2.15             # 25 C 冷态电阻 ohm
ALPHA_CU = 3.93e-3     # 铜电阻温度系数 /C
T_AMB = 25.0           # 环境温度 C
L = 1.254e-3           # 电感 H

F_PWM = 20e3           # 载波频率 Hz
ARR = 999              # 自动重装值
CNT = ARR + 1          # 1000 个计数
T_PWM = 1.0 / F_PWM    # 50 us

F_SQ = 500.0           # 注入方波频率 Hz
T_SQ = 1.0 / F_SQ      # 2 ms
D = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5   # 基础占空比
SQ_AMP_CNT = 100.0     # 方波幅度（计数），±100 -> duty ±10% -> ±1.26 V
SQ_AMP_DUTY = SQ_AMP_CNT / CNT
DUTY_HI = (D * ARR + SQ_AMP_CNT) / CNT
DUTY_LO = (D * ARR - SQ_AMP_CNT) / CNT
V_DC = VBUS * (DUTY_HI + DUTY_LO) / 2.0

FC = 1590.0            # 电流滤波截止频率 Hz
TAU_F = 1.0 / (2.0 * np.pi * FC)

LSB = 1.611e-3         # 电流采样 1 LSB = 1.611 mA
F_S = 20e3             # 采样率 Hz（与载波同频）
T_S = 1.0 / F_S        # 50 us，ZOH 保持时间

DT_MAX = 25.0          # 演示用：初始稳态温升目标 C
TAU_TH = 30e-3         # 热时间常数 s（夸张值，实际电机为分钟级）
RTH = 0.0              # 在下面按初始功率反推

T_END = 60e-3          # 仿真时长 s
DT = 0.1e-6            # 仿真步长 0.1 us
N = int(round(T_END / DT))
N_PWM = int(round(T_PWM / DT))          # 500 步/载波周期
N_SQ = int(round(T_SQ / DT))            # 20000 步/方波周期

# =============================================================================
# 2. 生成 PWM 电压
# =============================================================================
t = np.arange(N) * DT

kk = np.arange(N)
# 方波：前半周期 +1，后半周期 -1（用整数索引，避免浮点取模在周期边界的抖动）
sq = np.where((kk % N_SQ) < N_SQ // 2, 1.0, -1.0)
ccr = D * ARR + SQ_AMP_CNT * sq

# 锯齿载波 0..ARR（同样用整数索引）
cnt = ((kk % N_PWM) * CNT) // N_PWM

# |CCR| 直接与原始计数器 CNT 比较；|CCR| > ARR 时整周期输出（100%）
on = cnt < np.abs(ccr)

# CCR>=0 输出 +VBUS，CCR<0 输出 -VBUS；关断期间为 0（符号-幅值驱动）
u = np.where(ccr >= 0.0, VBUS, -VBUS) * on

# =============================================================================
# 3. 时域积分（RL + 一阶 RC 滤波 + 热模型）
# =============================================================================
i = np.zeros(N)
i_f = np.zeros(N)
T = T_AMB
R = RA0
a = math.exp(-R * DT / L)
b = (1.0 - a) / R
af = DT / TAU_F

# 以稳态初始条件起步，避免前几毫秒的启动瞬态
V_SQ = VBUS * SQ_AMP_DUTY
I_DC = V_DC / RA0
I_P = (V_SQ / RA0) * math.tanh(RA0 / (4.0 * F_SQ * L))
I0 = I_DC - I_P
P0 = RA0 * (I_DC**2 + I_P**2 / 3.0)      # 初始平均功率估计
RTH = DT_MAX / max(P0, 1e-9)             # 自动缩放，避免大电流时热模型发散
S_PRE = (-V_SQ + V_DC - RA0 * I0) / L
IF0 = I0 - TAU_F * S_PRE
i[0] = I0
i_f[0] = IF0

ik = I0
ifk = IF0
p_acc = 0.0
R_hist = []
for k in range(N - 1):
    ik = a * ik + b * u[k]          # 精确指数更新（R 在载波周期内不变）
    i[k + 1] = ik

    ifk += af * (ik - ifk)           # 一阶 RC 低通
    i_f[k + 1] = ifk

    p_acc += ik * ik * R

    if (k + 1) % N_PWM == 0:         # 每个载波周期更新一次温度/电阻
        P = p_acc / N_PWM
        T += (P * RTH - (T - T_AMB)) / TAU_TH * T_PWM
        R = RA0 * (1.0 + ALPHA_CU * (T - T_AMB))
        a = math.exp(-R * DT / L)
        b = (1.0 - a) / R
        p_acc = 0.0
        R_hist.append(R)

# =============================================================================
# 4. 统计量
# =============================================================================
k_end = int(round(58e-3 / DT))          # 最后 2 ms
seg = slice(k_end, N)
i_mean = float(np.mean(i_f[seg]))
i_pp = float(np.max(i_f[seg]) - np.min(i_f[seg]))
i_pp_raw = float(np.max(i[seg]) - np.min(i[seg]))
R_end = float(R)
T_end = float(T)

k_edge = int(round(2e-3 / DT))           # 2 ms 负->正跳变
i_edge = float(i[k_edge])
di_raw_50 = float(i[k_edge + N_PWM] - i[k_edge])
di_filt_50 = float(i_f[k_edge + N_PWM] - i_f[k_edge])
di_f_seq = [float(i_f[k_edge + n * N_PWM] - i_f[k_edge + (n - 1) * N_PWM])
            for n in range(1, 5)]
di_r_seq = [float(i[k_edge + n * N_PWM] - i[k_edge + (n - 1) * N_PWM])
            for n in range(1, 5)]
slope0 = (VBUS * DUTY_HI - RA0 * i_edge) / L

print("=" * 64)
print("一阶 RL 方波注入仿真结果")
print("=" * 64)
print(f"高电平半周 {VBUS*DUTY_HI:+.3f} V,  低电平半周 {VBUS*DUTY_LO:+.3f} V")
print(f"平均电压 {V_DC:+.3f} V")
print(f"冷态平均电流理论 {V_DC/RA0:.4f} A")
print(f"稳态平均电流(仿真) {i_mean:.4f} A")
print(f"纹波峰峰: 原始 {i_pp_raw*1000:.1f} mA, 滤波后 {i_pp*1000:.1f} mA")
print(f"R: {RA0:.3f} -> {R_end:.3f} ohm,  T: {T_AMB:.1f} -> {T_end:.1f} C")
print(f"2 ms 跳变处 i={i_edge:+.4f} A, 平均电流初始斜率(理论) {slope0:.0f} A/s")
print(f"跳变后 50 us: 原始 di={di_raw_50*1000:.1f} mA, 滤波后 di={di_filt_50*1000:.1f} mA")
print("跳变后前 4 个 50us 增量 (原始): "
      + ", ".join(f"{v*1000:.1f}" for v in di_r_seq) + " mA")
print("跳变后前 4 个 50us 增量 (滤波): "
      + ", ".join(f"{v*1000:.1f}" for v in di_f_seq) + " mA")
print(f"RC 滤波 500 Hz: |H|={1/np.sqrt(1+(F_SQ/FC)**2):.4f}, "
      f"滞后 {-np.degrees(np.arctan(F_SQ/FC)):.1f} deg")

# =============================================================================
# 4b. ADC：20 kHz 采样 + 1 LSB 量化 + 50 us ZOH
# =============================================================================
ks = np.arange(0, N, N_PWM)             # 20 kHz 采样点（与载波同步）
i_s = i_f[ks]                            # 采样瞬间的滤波后电流
i_q = np.floor(i_s / LSB + 0.5) * LSB    # 四舍五入量化到 1 LSB
q_err = i_q - i_s
i_meas = np.repeat(i_q, N_PWM)[:N]       # ZOH：保持到下一个采样点

kq0 = k_edge // N_PWM                    # 2 ms 对应的采样序号（=40）
di_meas = np.diff(i_q[kq0:kq0 + 5])      # 跳变后前 4 个采样增量

print("-" * 64)
print(f"ADC: 1 LSB = {LSB*1e3:.3f} mA, 20 kHz 采样 + ZOH(50 us)")
print(f"量化误差: RMS {np.sqrt(np.mean(q_err**2))*1e3:.3f} mA "
      f"({np.sqrt(np.mean(q_err**2))/LSB:.3f} LSB), "
      f"max {np.max(np.abs(q_err))*1e3:.3f} mA")
print("2 ms 后前 4 个采样增量 (测得): "
      + ", ".join(f"{v*1e3:.2f}" for v in di_meas) + " mA")
print("                              ("
      + ", ".join(f"{v/LSB:.0f}" for v in di_meas) + " LSB)")
print("同一区间 (滤波后):            "
      + ", ".join(f"{v*1e3:.2f}" for v in di_f_seq) + " mA")

# =============================================================================
# 5. 绘图
# =============================================================================
fig = plt.figure(figsize=(13.5, 10.5))
gs = fig.add_gridspec(3, 2, height_ratios=[1.0, 1.25, 1.15], hspace=0.38, wspace=0.22)
ax1 = fig.add_subplot(gs[0, 0])
ax2 = fig.add_subplot(gs[0, 1])
ax3 = fig.add_subplot(gs[1, 0])
ax4 = fig.add_subplot(gs[1, 1])
ax5 = fig.add_subplot(gs[2, :])

# ---- (a) CCR 参考值 ----
m = t < 4e-3
ax1.plot(t[m] * 1e3, ccr[m], lw=1.6, color="#c0392b")
ax1.axhline(0, color="0.5", lw=0.8)
ax1.axhline(D * ARR, color="0.5", lw=0.8, ls="--")
ax1.set_xlim(0, 4)
ax1.set_ylim(ccr.min() - 150, ccr.max() + 150)
ax1.set_xlabel("时间 (ms)")
ax1.set_ylabel("CCR (计数)")
ax1.set_title(f"(a) CCR = D·ARR + 100·square(2π·500t)，D={D:g}")
ax1.grid(alpha=0.3)
if ccr.min() < 0:
    _txt = "负半周 CCR<0\n取 |CCR| 并反转电压"
else:
    _txt = (f"D={D:g}：CCR 始终 >0\nH 桥不反转，电压 "
            f"{VBUS*DUTY_LO:.2f}~{VBUS*DUTY_HI:.2f} V")
ax1.annotate(_txt, xy=(1.0, ccr.min()),
             xytext=(1.2, ccr.min() + 0.42 * (ccr.max() - ccr.min())),
             fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#c0392b"),
             color="#c0392b", va="center",
             bbox=dict(fc="white", ec="#c0392b", alpha=0.9, lw=0.6))

# ---- (b) PWM 电压（0-4 ms，看 500 Hz 包络） ----
w = t <= 4e-3
n_pwm_tot = N // N_PWM
u_mean = u[:n_pwm_tot * N_PWM].reshape(n_pwm_tot, N_PWM).mean(axis=1)
t_mean = (np.arange(n_pwm_tot) + 0.5) * T_PWM * 1e3
ax2.plot(t[w] * 1e3, u[w], lw=0.4, color="#2c3e50", alpha=0.55, label="PWM 输出")
ax2.step(t_mean, u_mean, where="post", lw=1.7, color="#c0392b",
         label="每载波周期平均（500 Hz 包络）")
ax2.set_xlim(0, 4)
ax2.set_ylim(-1.0, 14.0)
ax2.set_xlabel("时间 (ms)")
ax2.set_ylabel("电压 (V)")
ax2.set_title("(b) 桥臂输出电压（0–4 ms）：高频 PWM 与 500 Hz 包络")
ax2.grid(alpha=0.3)
ax2.legend(loc="upper right", fontsize=8, framealpha=0.9)
if DUTY_LO >= 0:
    _lab = f"+12.6 V：{DUTY_HI*100:.1f}% / {DUTY_LO*100:.1f}% duty"
else:
    _lab = f"+12.6 V {DUTY_HI*100:.1f}% / -12.6 V {abs(DUTY_LO)*100:.1f}% duty"
ax2.text(0.12, 13.2, _lab, fontsize=7.5, color="#2c3e50", va="top",
         bbox=dict(fc="white", ec="none", alpha=0.9))

# ---- (c) 原始/滤波电流（4 ms） ----
m4 = t < 4e-3
ax3.plot(t[m4] * 1e3, i[m4] * 1e3, lw=0.5, color="#7f8c8d", alpha=0.75,
         label="原始电流（含 20 kHz 纹波）")
ax3.plot(t[m4] * 1e3, i_f[m4] * 1e3, lw=1.8, color="#c0392b", label="RC 滤波后 (1.59 kHz)")
samp = np.arange(0, int(4e-3 / DT), N_PWM)
ax3.plot(t[samp] * 1e3, i_f[samp] * 1e3, "o", ms=2.8, color="#1f77b4",
         label="20 kHz 采样点")
ax3.axhline(0, color="0.6", lw=0.8)
ax3.set_xlim(0, 4)
_lo3 = min(i[m4].min(), i_f[m4].min()) * 1e3 - 100
_hi3 = max(i[m4].max(), i_f[m4].max()) * 1e3 + 100
ax3.set_ylim(_lo3, _hi3)
ax3.set_xlabel("时间 (ms)")
ax3.set_ylabel("电流 (mA)")
ax3.set_title("(c) 原始电流 vs 滤波后电流")
ax3.grid(alpha=0.3)
ax3.legend(loc="upper left", fontsize=8, framealpha=0.9)

# ---- (d) 跳变沿放大（相对 2 ms 时刻） ----
w2 = (t >= 1.90e-3) & (t <= 2.16e-3)
i_ref = i[k_edge]
if_ref = i_f[k_edge]
ax4.plot(t[w2] * 1e3, (i[w2] - i_ref) * 1e3, lw=0.9, color="#7f8c8d", label="原始")
ax4.plot(t[w2] * 1e3, (i_f[w2] - if_ref) * 1e3, lw=1.8, color="#c0392b", label="滤波")
samp2 = np.arange(int(1.90e-3 / DT), int(2.16e-3 / DT), N_PWM)
ax4.plot(t[samp2] * 1e3, (i_f[samp2] - if_ref) * 1e3, "o", ms=4.2,
         color="#1f77b4", label="采样")
ax4.axvline(2.0, color="0.5", lw=0.8, ls=":")
ax4.axhline(0, color="0.7", lw=0.7)
ax4.set_xlim(1.90, 2.16)
y4 = (i[w2] - i_ref) * 1e3
y4f = (i_f[w2] - if_ref) * 1e3
lo4 = min(y4.min(), y4f.min()) - 20
hi4 = max(y4.max(), y4f.max()) + 25
ax4.set_ylim(lo4, hi4)
ax4.set_xlabel("时间 (ms)")
ax4.set_ylabel("Δi 相对 2 ms 时刻 (mA)")
ax4.set_title("(d) 2 ms 低→高电压跳变沿（相对 2 ms 时刻）")
ax4.grid(alpha=0.3)
ax4.legend(loc="lower left", fontsize=8, framealpha=0.9)
ax4.annotate(f"阶跃后 50 µs\n原始 Δi = {di_raw_50*1e3:.0f} mA\n"
             f"滤波后 Δi = {di_filt_50*1e3:.1f} mA",
             xy=(2.05, (i_f[int(2.05e-3 / DT)] - if_ref) * 1e3),
             xytext=(1.903, hi4 - 6),
             fontsize=8, arrowprops=dict(arrowstyle="->", color="k"),
             va="top", bbox=dict(fc="white", ec="0.8", alpha=0.9))

# ---- (e) 全程：温漂 + 电流 ----
nper = N // N_PWM
i3 = i[:nper * N_PWM].reshape(nper, N_PWM) * 1e3
i_min = i3.min(axis=1)
i_max = i3.max(axis=1)
i_f_mean = i_f[:nper * N_PWM].reshape(nper, N_PWM).mean(axis=1) * 1e3
tper = (np.arange(nper) + 0.5) * T_PWM * 1e3
ax5.fill_between(tper, i_min, i_max, color="#7f8c8d", alpha=0.25, lw=0,
                 label="原始电流包络")
ax5.plot(tper, i_f_mean, lw=1.6, color="#c0392b", label="滤波后电流（周期均值）")
ax5.axhline(0, color="0.6", lw=0.8)
ax5.set_xlim(0, T_END * 1e3)
ax5.set_ylim(i_min.min() - 80, i_max.max() + 80)
ax5.set_xlabel("时间 (ms)")
ax5.set_ylabel("电流 (mA)")
ax5.set_title(f"(e) 60 ms 全程：方波响应 + 电阻温漂（R {RA0:.2f}→{R_end:.2f} Ω）")
ax5.grid(alpha=0.3)
ax5.legend(loc="upper left", fontsize=8, framealpha=0.9)

ax5b = ax5.twinx()
R_series = np.asarray(R_hist)
tR = (np.arange(len(R_series)) + 1.0) * T_PWM * 1e3
ax5b.plot(tR, R_series, lw=1.8, color="#2980b9", label="R(T)")
ax5b.set_ylabel("R (Ω)", color="#2980b9")
ax5b.tick_params(axis="y", colors="#2980b9")
ax5b.set_ylim(RA0 - 0.02, R_series.max() + 0.05)
ax5b.legend(loc="upper right", fontsize=8)

fig.suptitle("一阶 RL 电路方波注入仿真（12.6 V, Ra=2.15 Ω, L=1.254 mH, 20 kHz, 500 Hz）",
             fontsize=13, y=0.985)

out = os.path.join(HERE, "fig_rl_pwm_sim.png")
fig.savefig(out, dpi=140, bbox_inches="tight")
plt.close(fig)
print("saved:", out)

# =============================================================================
# 6. ADC 测得电流（量化 + ZOH）专门图
# =============================================================================
fig2, axs = plt.subplots(3, 1, figsize=(13.5, 9.6),
                         gridspec_kw={"height_ratios": [1.15, 1.25, 0.9]})
fig2.subplots_adjust(hspace=0.42, left=0.07, right=0.98, top=0.94, bottom=0.07)


def _step(t_s, y_s, t_end):
    return np.append(t_s, t_end), np.append(y_s, y_s[-1])


# ---- (a) 0-4 ms 总览 ----
ax = axs[0]
sel = ks < int(4e-3 / DT)
ts, ys = _step(t[ks[sel]] * 1e3, i_q[sel] * 1e3, 4.0)
ax.plot(t[m4] * 1e3, i[m4] * 1e3, lw=0.5, color="#bdc3c7", alpha=0.8,
        label="原始电流（含 20 kHz 纹波）")
ax.plot(t[m4] * 1e3, i_f[m4] * 1e3, lw=1.3, color="#c0392b",
        label="RC 滤波后")
ax.step(ts, ys, where="post", lw=1.2, color="k",
        label=f"ADC 测得（1 LSB={LSB*1e3:.3f} mA + ZOH）")
ax.axhline(0, color="0.7", lw=0.7)
ax.set_xlim(0, 4)
_loa = min(i_q.min(), i_f.min()) * 1e3 - 100
_hia = max(i_q.max(), i_f.max()) * 1e3 + 100
ax.set_ylim(_loa, _hia)
ax.set_xlabel("时间 (ms)")
ax.set_ylabel("电流 (mA)")
ax.set_title("(a) 0–4 ms 总览")
ax.grid(alpha=0.3)
ax.legend(loc="upper center", ncol=3, fontsize=7.8, framealpha=0.95)

# ---- (b) 2 ms 跳变沿放大 ----
ax = axs[1]
sel2 = (ks >= int(1.95e-3 / DT)) & (ks <= int(2.15e-3 / DT))
ts2 = t[ks[sel2]] * 1e3
ys2 = i_q[sel2] * 1e3
ts2, ys2 = _step(ts2, ys2, 2.15)
w3 = (t >= 1.95e-3) & (t <= 2.15e-3)
ax.plot(t[w3] * 1e3, i_f[w3] * 1e3, lw=1.4, color="#c0392b", label="RC 滤波后（连续）")
ax.step(ts2, ys2, where="post", lw=1.5, color="k", label="ADC 测得（ZOH）")
ax.plot(t[ks[sel2]] * 1e3, i_q[sel2] * 1e3, "o", ms=5, color="#1f77b4",
        label="采样点（已量化）")
ax.axvline(2.0, color="0.5", lw=0.8, ls=":")
ax.axhline(0, color="0.7", lw=0.7)
ax.set_xlim(1.95, 2.15)
y2 = i_f[w3] * 1e3
lo2 = min(y2.min(), i_q[sel2].min() * 1e3) - 25
hi2 = max(y2.max(), i_q[sel2].max() * 1e3) + 45
ax.set_ylim(lo2, hi2)
ax.set_xlabel("时间 (ms)")
ax.set_ylabel("电流 (mA)")
ax.set_title("(b) 2 ms 低→高电压跳变沿：测得电流的阶梯")
ax.grid(alpha=0.3)
ax.legend(loc="lower right", fontsize=8, framealpha=0.95)

q0, q1 = i_q[kq0] * 1e3, i_q[kq0 + 1] * 1e3
ax.annotate(f"q0 = {q0:.2f} mA ({i_q[kq0]/LSB:.0f} LSB)\n"
            f"q1 = {q1:.2f} mA ({i_q[kq0+1]/LSB:.0f} LSB)\n"
            f"Δ = {di_meas[0]*1e3:.2f} mA = {di_meas[0]/LSB:.0f} LSB",
            xy=(2.05, q1), xytext=(1.953, hi2 - 6), fontsize=8.5,
            va="top", bbox=dict(fc="white", ec="0.8", alpha=0.95),
            arrowprops=dict(arrowstyle="->", color="k"))

# ---- (c) 量化误差 ----
ax = axs[2]
nshow = 400
ax.plot(t[ks[:nshow]] * 1e3, q_err[:nshow] / LSB, ".", ms=3.2, color="#2980b9")
ax.axhline(0.5, color="0.5", lw=0.9, ls="--")
ax.axhline(-0.5, color="0.5", lw=0.9, ls="--")
ax.axhline(0.0, color="0.5", lw=0.7)
ax.set_xlim(0, 20)
ax.set_ylim(-0.75, 0.75)
ax.set_xlabel("时间 (ms)")
ax.set_ylabel("量化误差 (LSB)")
ax.set_title("(c) 量化误差（采样瞬间，±0.5 LSB 理想范围）")
ax.grid(alpha=0.3)
ax.text(0.3, 0.58, f"RMS = {np.sqrt(np.mean(q_err**2))/LSB:.3f} LSB "
                   f"= {np.sqrt(np.mean(q_err**2))*1e3:.3f} mA",
        fontsize=9)

fig2.suptitle("电流采样链：RC 滤波 → 1 LSB 量化 → 50 µs ZOH",
              fontsize=13, y=0.985)
out2 = os.path.join(HERE, "fig_rl_adc.png")
fig2.savefig(out2, dpi=140, bbox_inches="tight")
plt.close(fig2)
print("saved:", out2)
