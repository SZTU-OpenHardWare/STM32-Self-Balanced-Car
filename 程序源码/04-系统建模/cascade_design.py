# -*- coding: utf-8 -*-
"""
三环串级整定：速度环 PI(50ms) → 角度环 PD(1ms) → 电流环(视为比例环节)
======================================================================

    v_ref ─→[PI + 一阶低通, 50ms]─→ θ_ref ─→[PD, 1ms]─→ i_ref ─→[电流环]─→ 车体
                 ↑                                                  │
                 └────────────── v（编码器, 50ms）←──────────────────┘

对象（balance_model.py，l=60mm）
    P_i(s) = Θ/I = -151.02/(s²-17.62²)      电流 → 角度
    P_v(s) = V/Θ = (g/s)(1 - s²/11.07²)     角度 → 速度

符号约定
    前倾 θ>0；正电流 = 车轮前推 = 车体后仰，故 P_i 带负号
    平衡律 u = Kp(θ-θ_ref) + Kd·θ̇，Kp、Kd 均为正

整定策略
    1. 角度环：极点配置到 ωθ=40 rad/s(6.4Hz)、ζ=0.9 —— 内环必须比外环快 5 倍以上
    2. 速度环：扫积分时间 Ti，对每个 Ti 反解增益使 PM 恰好 65°
    3. 速度环输出串一阶低通 τ=20ms(8Hz)：不加时 GM 只有 2.5dB，加了 6.6dB
    4. 1ms 离散仿真验证（含 50ms 速度环、电流限幅、倾角指令限幅）

运行：python cascade_design.py
"""

import os
import numpy as np
from scipy import signal
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# =============================================================================
# 一、对象与约束
# =============================================================================
M, M_W, R, L_COM = 0.500, 0.080, 0.0325, 0.060
G = 9.81
KT_OUT = 2.960                      # N/A，两轮折算到轮地
J_BODY = M * L_COM ** 2 / 3
J_W = 2 * 0.5 * 0.040 * R ** 2

A1 = (M + M_W) + J_W / R ** 2
JT = J_BODY + M * L_COM ** 2
D = A1 * JT - (M * L_COM) ** 2
KTH_GAIN = -M * L_COM * KT_OUT / D   # -151.02
OMEGA = np.sqrt(A1 * M * G * L_COM / D)      # 17.62 rad/s
OMEGA_Z = np.sqrt(M * G * L_COM / JT)        # 11.07 rad/s

I_MAX = 1.200                        # A，CL_REF_MAX=1200mA
T_SPD = 0.050                        # s，速度环周期
T_ANG = 0.001                        # s，角度环周期
I_MEA = 9.5874e-5                    # rad/LSB，Att_Pitch16
W_MEA = 1.52716e-4                   # rad/s per LSB，Att_GyroRaw
RPM_TO_MS = np.pi * 0.065 / 60.0     # 输出轴 1rpm → m/s

# =============================================================================
# 二、对象与回路
# =============================================================================
def plant_i():
    return signal.TransferFunction([KTH_GAIN], [1, 0, -OMEGA ** 2])


def plant_v():
    return signal.TransferFunction([-JT, 0, M * G * L_COM], [M * L_COM, 0])


def design_angle(omega_th=40.0, zeta=0.9):
    """闭环特征式 s² + |Kθ|Kd·s + (|Kθ|Kp - ω²) = 0，配到 s²+2ζωθ s+ωθ²"""
    kd = 2 * zeta * omega_th / abs(KTH_GAIN)
    kp = (omega_th ** 2 + OMEGA ** 2) / abs(KTH_GAIN)
    return kp, kd


def inner_closed(kp, kd):
    """θ/θ_ref = -P·Kp/(1 - P·(Kp+Kd s))"""
    p = plant_i()
    num = np.polymul([-kp], np.asarray(p.num).ravel())
    den = np.polyadd(np.asarray(p.den).ravel(),
                     -np.polymul(np.asarray(p.num).ravel(), [kd, kp]))
    return signal.TransferFunction(num, den)


def loop_L(w, kp_v, ti, g_th, tau_lp):
    """速度环开环 L(s) = C_v·G_θ·P_v·e^{-sT/2}·1/(1+sτ)"""
    s = 1j * w
    c = kp_v * (s + 1 / ti) / s
    _, gv = signal.freqresp(plant_v(), w=[w])
    _, gth = signal.freqresp(g_th, w=[w])
    return (c * gv[0] * gth[0] * np.exp(-s * T_SPD / 2) / (1 + s * tau_lp))


def design_speed(kp_a, kd_a, ti, tau_lp, pm_deg=65.0):
    """扫频率找相位降到 -(180-PM) 的点作为穿越，再定增益使 |L|=1"""
    g_th = inner_closed(kp_a, kd_a)
    w = np.logspace(-2, 3, 8000)
    ph = np.unwrap(np.angle([loop_L(x, 1.0, ti, g_th, tau_lp) for x in w]))
    target = np.radians(-180.0 + pm_deg)

    idx = None
    for i in range(len(w) - 1):
        if ph[i] > target >= ph[i + 1]:
            idx = i
            break
    if idx is None:
        return None

    frac = (ph[idx] - target) / (ph[idx] - ph[idx + 1])
    wc = w[idx] * (w[idx + 1] / w[idx]) ** frac
    kp_v = 1.0 / abs(loop_L(wc, 1.0, ti, g_th, tau_lp))

    # 增益裕度：穿越点之后第一个 -180° 交叉
    lw = np.array([loop_L(x, kp_v, ti, g_th, tau_lp) for x in w])
    p2 = np.unwrap(np.angle(lw))
    gm = np.inf
    for i in range(idx, len(w) - 1):
        if (p2[i] + np.pi) * (p2[i + 1] + np.pi) < 0:
            gm = -20 * np.log10(abs(lw[i]))
            break
    return kp_v, wc, gm


# =============================================================================
# 三、1ms 离散仿真
# =============================================================================
def simulate(kp_a, kd_a, kp_v, ti, tau_lp, v_ref=0.5, t_end=6.0,
             ang_lim=0.14, i_lim=I_MAX, th0=0.0):
    n = int(t_end / T_ANG)
    y = np.array([0.0, 0.0, th0, 0.0])       # x, v, θ, ω
    integ, cmd_raw, th_lp = 0.0, 0.0, 0.0
    log = np.zeros((n, 6))

    for k in range(n):
        # 速度环：50ms 更新一次原始指令
        if k % int(T_SPD / T_ANG) == 0:
            e = v_ref - y[1]
            integ += e * T_SPD
            cmd_raw = kp_v * (e + integ / ti)

        # 一阶低通：1ms 跑，输入是 50ms 阶梯
        th_lp += (cmd_raw - th_lp) * T_ANG / (tau_lp + T_ANG)
        th_ref = float(np.clip(th_lp, -ang_lim, ang_lim))

        i = kp_a * (y[2] - th_ref) + kd_a * y[3]
        i = float(np.clip(i, -i_lim, i_lim))
        F = KT_OUT * i

        def der(st):
            _, vv, tt, ww = st
            ax = (JT * F - (M * L_COM) ** 2 * G * tt) / D
            al = (A1 * M * G * L_COM * tt - M * L_COM * F) / D
            return np.array([vv, ax, ww, al])

        k1 = der(y); k2 = der(y + 0.5 * T_ANG * k1)
        k3 = der(y + 0.5 * T_ANG * k2); k4 = der(y + T_ANG * k3)
        y = y + T_ANG * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        log[k] = [k * T_ANG, y[1], y[2], i, th_ref, y[0]]
    return log


# =============================================================================
# 四、主流程
# =============================================================================
def main():
    print("=" * 80)
    print(f"对象：Θ/I = {KTH_GAIN:.2f}/(s²-{OMEGA:.2f}²)   "
          f"V/Θ = (g/s)(1-s²/{OMEGA_Z:.2f}²)")
    print("=" * 80)

    # ---------- 角度环 ----------
    OM_TH, ZETA = 40.0, 0.9
    kp_a, kd_a = design_angle(OM_TH, ZETA)
    g_th = inner_closed(kp_a, kd_a)
    poles = np.roots(np.asarray(g_th.den).ravel())
    print(f"\n[角度环 PD, 1ms]  ωθ={OM_TH:.0f} rad/s ({OM_TH/2/np.pi:.1f}Hz), ζ={ZETA}")
    print(f"  Kp = {kp_a:.3f} A/rad     Kd = {kd_a:.4f} A/(rad/s)")
    print(f"  闭环极点 {np.round(poles,2)}    直流增益 "
          f"{abs(np.polyval(g_th.num,0)/np.polyval(g_th.den,0)):.3f}")

    # ---------- 速度环：扫 Ti ----------
    TAU_LP = 1.0 / 64.0        # 15.6ms，1ms 循环里用 >>4 实现
    print(f"\n[速度环 PI + {1/(2*np.pi*TAU_LP):.0f}Hz 低通, 50ms]  目标 PM=65°")
    print(f"{'Ti(s)':>7} {'ωc(rad/s)':>10} {'fc(Hz)':>7} {'Kp_v':>8} "
          f"{'GM(dB)':>8} {'1°:rpm':>8}")
    table = []
    for ti in [0.3, 0.5, 0.8, 1.2, 2.0, 3.0, 5.0]:
        r = design_speed(kp_a, kd_a, ti, TAU_LP)
        if r is None:
            print(f"{ti:7.1f}    —— 相位降不到 -115°（积分过强，双积分器吃光裕度）")
            continue
        kp_v, wc, gm = r
        table.append((ti, kp_v, wc, gm))
        print(f"{ti:7.1f} {wc:10.2f} {wc/2/np.pi:7.2f} {kp_v:8.3f} "
              f"{gm:8.1f} {kp_v*RPM_TO_MS/I_MEA:8.2f}")

    TI_PICK = 2.0
    row = [r for r in table if abs(r[0] - TI_PICK) < 1e-9][0]
    _, kp_v, wc, gm = row
    pm = 65.0

    # 对比：不加低通
    r0 = design_speed(kp_a, kd_a, TI_PICK, 0.0)
    print(f"\n  选定 Ti={TI_PICK:.1f}s：Kp_v={kp_v:.3f} rad/(m/s)，"
          f"ωc={wc:.2f} rad/s ({wc/2/np.pi:.2f}Hz)，PM=65°，GM={gm:.1f}dB")
    if r0:
        print(f"  对照（不加低通）：Kp_v={r0[0]:.3f}，ωc={r0[1]:.2f}，GM={r0[2]:.1f}dB"
              f" —— 裕度明显更薄")

    # ---------- 仿真 ----------
    print("\n[1ms 离散仿真] 0→0.5 m/s 阶跃，电流限幅 ±1.2A，倾角指令限幅 ±8°")
    log = simulate(kp_a, kd_a, kp_v, TI_PICK, TAU_LP, v_ref=0.5, t_end=6.0)
    v = log[:, 1]
    t_90 = np.argmax(v > 0.45 * 1.0) * T_ANG
    print(f"  上升(到90%): {t_90*1000:.0f} ms   2s: {v[2000]:.3f}   6s: {v[-1]:.3f} m/s")
    print(f"  超调 {(v.max()-0.5)/0.5*100:.1f}%   峰值电流 {abs(log[:,3]).max()*1000:.0f} mA"
          f"   (限幅 {'触顶' if abs(log[:,3]).max() >= I_MAX*0.99 else '未触顶'})")
    print(f"  峰值倾角 {np.degrees(abs(log[:,2]).max()):.1f}°，"
          f"倾角指令峰值 {np.degrees(abs(log[:,4]).max()):.1f}°")

    log0 = simulate(kp_a, kd_a, kp_v, TI_PICK, TAU_LP, v_ref=0.0, t_end=3.0, th0=np.radians(5))
    print(f"  抗扰（初始 5° 倾角）：3s 后倾角 {np.degrees(log0[-1,2]):.2f}°，"
          f"速度 {log0[-1,1]:.3f} m/s")

    # ---------- 固件系数 ----------
    kp_a_i = kp_a * I_MEA * 1000        # mA/LSB
    kd_a_i = kd_a * W_MEA * 1000        # mA/LSB
    kp_v_i = kp_v * RPM_TO_MS / I_MEA   # LSB(角度)/rpm
    ki_v_i = kp_v_i * T_SPD / TI_PICK   # 每 50ms 积分增量 LSB/rpm
    print("\n[固件系数]")
    print(f"  角度环 Kp = {kp_a_i:.3f} mA/LSB 角  → Q1000 = {round(kp_a_i*1000)}")
    print(f"  角度环 Kd = {kd_a_i:.4f} mA/LSB 陀螺 → Q1000 = {round(kd_a_i*1000)}")
    print(f"  速度环 Kp = {kp_v_i:.2f} LSB 角/rpm → Q1000 = {round(kp_v_i*1000)}")
    print(f"  速度环 Ki = {ki_v_i:.2f} LSB 角/rpm/50ms → Q1000 = {round(ki_v_i*1000)}")
    print(f"  速度环低通 τ={TAU_LP*1000:.1f}ms → 1ms 循环里 th_cmd += (th_raw-th_cmd)>>4")

    # ---------- 出图 ----------
    here = os.path.dirname(os.path.abspath(__file__))
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 7.2), sharex=True)
    ax[0].plot(log[:, 0], log[:, 1], lw=1.8)
    ax[0].axhline(0.5, ls="--", color="0.6", lw=0.9)
    ax[0].set_ylabel("v (m/s)")
    ax[1].plot(log[:, 0], np.degrees(log[:, 2]), lw=1.6, label="theta")
    ax[1].plot(log[:, 0], np.degrees(log[:, 4]), lw=1.0, ls="--", label="theta_ref")
    ax[1].set_ylabel("deg"); ax[1].legend(fontsize=8)
    ax[2].plot(log[:, 0], log[:, 3] * 1000, lw=1.2)
    ax[2].axhline(1200, ls=":", color="tab:red", lw=0.9)
    ax[2].axhline(-1200, ls=":", color="tab:red", lw=0.9)
    ax[2].set_ylabel("i (mA)"); ax[2].set_xlabel("time (s)")
    for a in ax:
        a.grid(alpha=0.3)
    ax[0].set_title(f"Speed step 0->0.5 m/s   PM=65 deg, wc={wc:.1f} rad/s, GM={gm:.1f} dB")
    plt.tight_layout()
    plt.savefig(os.path.join(here, "fig_cascade.png"), dpi=130)
    plt.close()

    # ---------- markdown ----------
    with open(os.path.join(here, "cascade_gains.md"), "w", encoding="utf-8") as f:
        f.write("# 三环串级整定结果（PM = 65°）\n\n")
        f.write(f"对象：Θ/I = {KTH_GAIN:.2f}/(s²-{OMEGA:.2f}²)，"
                f"V/Θ = (g/s)(1-s²/{OMEGA_Z:.2f}²)\n\n")
        f.write("## 角度环 PD（1ms，内环）\n\n")
        f.write(f"- ωθ = {OM_TH:.0f} rad/s（{OM_TH/2/np.pi:.1f} Hz），ζ = {ZETA}\n")
        f.write(f"- **Kp = {kp_a:.3f} A/rad**，**Kd = {kd_a:.4f} A/(rad/s)**\n")
        f.write(f"- 闭环极点 {np.round(poles,2)}\n\n")
        f.write("## 速度环 PI + 一阶低通（50ms，外环）\n\n")
        f.write(f"- **Kp_v = {kp_v:.3f} rad/(m/s)**，**Ti = {TI_PICK:.1f} s**\n")
        f.write(f"- 低通 τ = {TAU_LP*1000:.0f} ms（{1/(2*np.pi*TAU_LP):.0f} Hz）\n")
        f.write(f"- 穿越 {wc:.2f} rad/s（{wc/2/np.pi:.2f} Hz），PM = 65.0°，GM = {gm:.1f} dB\n")
        f.write(f"- 传递函数 C_v(s) = {kp_v:.3f}(1 + 1/({TI_PICK:.1f}s))·1/({TAU_LP:.3f}s+1)\n\n")
        f.write("## 固件整数系数（Q1000）\n\n")
        f.write("| 项 | 物理单位 | 固件单位 | Q1000 |\n|---|---|---|---|\n")
        f.write(f"| 角度 Kp | {kp_a:.3f} A/rad | {kp_a_i:.3f} mA/LSB | **{round(kp_a_i*1000)}** |\n")
        f.write(f"| 角度 Kd | {kd_a:.4f} A/(rad/s) | {kd_a_i:.4f} mA/LSB | **{round(kd_a_i*1000)}** |\n")
        f.write(f"| 速度 Kp | {kp_v:.3f} rad/(m/s) | {kp_v_i:.2f} LSB/rpm | **{round(kp_v_i*1000)}** |\n")
        f.write(f"| 速度 Ki | {kp_v/TI_PICK:.4f} rad/(m/s·s) | {ki_v_i:.2f} LSB/rpm/50ms | **{round(ki_v_i*1000)}** |\n\n")
        f.write("## 仿真\n\n")
        f.write(f"- 0→0.5 m/s：上升 {t_90*1000:.0f} ms，超调 {(v.max()-0.5)/0.5*100:.1f}%，"
                f"峰值电流 {abs(log[:,3]).max()*1000:.0f} mA，峰值倾角 {np.degrees(abs(log[:,2]).max()):.1f}°\n")
        f.write(f"- 初始 5° 倾角：3s 后倾角 {np.degrees(log0[-1,2]):.2f}°，速度 {log0[-1,1]:.3f} m/s\n")

    print("\n已写 cascade_gains.md、fig_cascade.png")


if __name__ == "__main__":
    main()
