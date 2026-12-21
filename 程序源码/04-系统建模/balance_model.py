# -*- coding: utf-8 -*-
"""
双轮平衡车（一阶倒立摆）传递函数建模
=====================================

模型假设
    1. 车体视为刚体摆杆，绕轮轴摆动；两轮同速，只做直线运动（不建模转向）
    2. 车轮纯滚动不打滑；左右两电机特性一致，输出力矩相加
    3. 角度 θ 取"车体偏离竖直向上"的夹角，前倾为正；x 为前进方向位移
    4. 小角度线性化（sinθ≈θ, cosθ≈1, θ̇²≈0）

拉格朗日推导（线性化后）
    A1 = (M+m) + Jw/R²                                    ← 平移等效质量
    (A1)·s²·X + (M·l)·s²·Θ = F                            ← 平动方程
    (M·l)·s²·X + [(J+M·l²)·s² - M·g·l]·Θ = 0              ← 转动方程

    D = A1·(J+M·l²) - (M·l)²                              ← 耦合惯量
    Θ(s)/F(s) = -M·l / [ D·s² - A1·M·g·l ]
    X(s)/Θ(s) = (g/s²)·[1 - (J+M·l²)s²/(M·g·l)]           ← 低频退化为 g/s²

    输入换成电流 I：
        F = 2·n·η·Kt·I / R                                ← 两轮，经减速箱
        Θ(s)/I(s) = -(M·l)·(2nηKt/R) / [ D·s² - A1·M·g·l ]

运行
    python balance_model.py            打印推导结果 + 出图 + 写 results.md
"""

import os
import numpy as np
import sympy as sp
from scipy import signal
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# =============================================================================
# 一、参数（★ 为必须实测；? 为假设值）
# =============================================================================
G = 9.81                      # 重力加速度 m/s²

M_BODY = 0.300                # 车体（电池、电路板、支架）质量 kg  ★称重
M_MOTOR = 0.100               # 单个电机质量 kg（电机装在车体上，随车体摆动）
N_MOTOR = 2
M = M_BODY + N_MOTOR * M_MOTOR        # 摆杆总质量 = 0.500 kg

M_WHEEL = 0.040               # 单个车轮质量 kg
N_WHEEL = 2
M_W = N_WHEEL * M_WHEEL               # 车轮总质量 = 0.080 kg

R = 0.065 / 2                 # 车轮半径 m（直径 65mm）

L_COM = 0.060                 # 实测：轮轴中心 → 车体重心 的竖直距离 m（直尺找平衡点量的）
                              # 2026-12-08 实测 60mm，替换原估计值 100mm

K_SHAPE = 1.0 / 3.0           # ?车体绕自身重心的转动惯量形状系数 J = K·M·l²
                              #   均质细杆（长度 2l）= 1/3；实测后覆盖

J_WHEEL_FACTOR = 0.5          # ?车轮转动惯量系数 J_w = 0.5·m_w·R²（均质圆盘）

# ---- 电机参数：来自 02 工程的实测 Ce 与铭牌 ----
CE_V_PER_RPM = 0.000905       # 反电动势系数 V/rpm（转子侧，02 工程实测）
GEAR_N = 9.27666              # 减速比（02 工程实测）
ETA_GEAR = 0.60               # ?减速箱效率，JGA25-370 典型 0.5~0.7，未实测
RA = 2.15                     # 电枢电阻 Ω（铭牌额定），仅在电压输入时用到
TE_US = 720                   # 电磁时间常数 us（02 工程实测），同上

# =============================================================================
# 二、符号推导
# =============================================================================
s, Ms, mw, Rs, ls, Js, Jws, gs, Fs, Xs, Ths = sp.symbols(
    "s M m R l J Jw g F X Theta")

A1 = (Ms + mw) + Jws / Rs**2
eq_x = A1 * s**2 * Xs + Ms * ls * s**2 * Ths - Fs
eq_th = Ms * ls * s**2 * Xs + (Js + Ms * ls**2) * s**2 * Ths - Ms * gs * ls * Ths

sol = sp.solve([eq_x, eq_th], [Xs, Ths], dict=True)[0]
ThF = sp.simplify(sol[Ths] / Fs)          # 角度 / 轮地作用力
XF = sp.simplify(sol[Xs] / Fs)            # 位移 / 轮地作用力
VTh = sp.simplify(s * sol[Xs] / sol[Ths])  # 速度 / 角度


def derive(l_com, j_body=None, eta=ETA_GEAR):
    """按给定几何参数把符号式代成数值，返回 dict。"""
    j_body = K_SHAPE * M * l_com**2 if j_body is None else j_body
    jw = J_WHEEL_FACTOR * M_WHEEL * R**2 * N_WHEEL

    # 力 → 角度： Θ/F = -M l / (D s² - A1 M g l)
    a1 = (M + M_W) + jw / R**2
    d = a1 * (j_body + M * l_com**2) - (M * l_com) ** 2
    c = a1 * M * G * l_com
    num_th = -M * l_com
    # 极点：D s² - c = 0 → s = ±sqrt(c/D)
    omega = np.sqrt(c / d)

    kt = CE_V_PER_RPM * 60.0 / (2 * np.pi)      # N·m/A（转子侧）
    kt_out = N_MOTOR * GEAR_N * eta * kt / R    # N/A（轮地作用力 / 电枢电流）

    th_over_f = signal.TransferFunction([num_th], [d, 0, -c])
    th_over_i = signal.TransferFunction([num_th * kt_out], [d, 0, -c])

    # 规范形：Θ/I = Kθ/(s² - ω²)，Kθ 的单位是 rad/s²/A（不是"静态增益"，
    # 不稳定对象没有真正的静态工作点，只报这个系数才是唯一确定的）
    k_theta = num_th * kt_out / d
    # 速度/角度：低频严格等于 g/s，转折角频率 ωz
    omega_z = np.sqrt(M * G * l_com / (j_body + M * l_com**2))

    # 速度/角度：V/Θ = (Mgl - Jt·s²) / (Ml·s)，低频退化为 g/s
    jt = j_body + M * l_com**2
    v_over_th = signal.TransferFunction([-jt, 0, M * G * l_com], [M * l_com, 0])
    return dict(l=l_com, J=j_body, Jw=jw, A1=a1, D=d, C=c, omega=omega,
                K_theta=k_theta, omega_z=omega_z,
                Kt=kt, Kt_out=kt_out, ThF=th_over_f, ThI=th_over_i, VTh=v_over_th)


# =============================================================================
# 三、数值结果
# =============================================================================
def fmt_tf(tf):
    n, dd = np.asarray(tf.num), np.asarray(tf.den)
    return f"num={np.array2string(n, precision=5)}, den={np.array2string(dd, precision=5)}"


def main():
    print("=" * 74)
    print("符号结果")
    print("=" * 74)
    print("Θ(s)/F(s) =", sp.factor(sp.simplify(ThF)))
    print("V(s)/Θ(s) =", sp.factor(sp.simplify(VTh)))
    print()

    cases = [0.040, 0.050, L_COM, 0.080, 0.100]
    rows = []
    print("=" * 80)
    print("规范形：Θ(s)/I(s) = Kθ/(s²-ω²)        V(s)/Θ(s) = (g/s)·(1 - s²/ωz²)")
    print("=" * 80)
    print(f"{'l(mm)':>6} {'J(kg·m²)':>11} {'ω(rad/s)':>10} {'Kθ(rad/s²/A)':>14} "
          f"{'ωz(rad/s)':>10} {'a/i(m/s²/A)':>12}")
    print("-" * 80)
    for lc in cases:
        r = derive(lc)
        # 等效"静态"关系：a = gθ，θ/i = |Kθ|/ω²  →  a/i = g·|Kθ|/ω²
        a_per_i = G * abs(r["K_theta"]) / r["omega"] ** 2
        rows.append((lc, r, a_per_i))
        print(f"{lc*1000:6.0f} {r['J']:11.3e} {r['omega']:10.2f} {r['K_theta']:14.2f} "
              f"{r['omega_z']:10.2f} {a_per_i:12.3f}")
    print("-" * 80)
    print(f"Kt(转子) = {rows[0][1]['Kt']:.4e} N·m/A   "
          f"两轮折算到轮地 = {rows[0][1]['Kt_out']:.3f} N/A")
    print(f"静态比 a/i = (F/i)/A1 = {rows[0][1]['Kt_out']:.3f}/{rows[0][1]['A1']:.3f} "
          f"= {rows[0][1]['Kt_out']/rows[0][1]['A1']:.3f} m/s²/A  （与 l 无关）")

    # ---- 设计点（实测 l）----
    r0 = derive(L_COM)
    a_per_i = G * abs(r0["K_theta"]) / r0["omega"] ** 2
    print("-" * 80)
    print(f"设计点 l={L_COM*1000:.0f}mm：")
    print(f"  Θ/I = {r0['K_theta']:.2f} / (s² - {r0['omega']:.2f}²)"
          f"   极点 {r0['omega']:.2f} rad/s = {r0['omega']/(2*np.pi):.2f} Hz")
    print(f"  V/Θ = (g/s)(1 - s²/{r0['omega_z']:.2f}²)")
    print(f"  准静态：1A 可维持 {a_per_i:.2f} m/s² 的加速度；每 1° 倾角需 {G*np.pi/180/a_per_i*1000:.0f} mA")
    print(f"  建议直立环带宽 ≥ 2~3 倍极点 = {2*r0['omega']:.0f}~{3*r0['omega']:.0f} rad/s"
          f"（{2*r0['omega']/(2*np.pi):.1f}~{3*r0['omega']/(2*np.pi):.1f} Hz）")
    print()

    # ---- 图 1：θ 对 1A 阶跃的响应（发散即不稳定）----
    # 只画 100ms：不稳定极点 17.6 rad/s，0.15s 就发散到 170°，图上反而看不出东西
    base = derive(L_COM)
    t = np.linspace(0, 0.10, 1200)
    _, y = signal.step(base["ThI"], T=t)
    plt.figure(figsize=(7, 3.6))
    plt.plot(t * 1000, np.degrees(y), lw=1.8)
    plt.axhline(0, color="0.6", lw=0.8)
    plt.title(f"Tilt vs 1 A step (l={base['l']*1000:.0f} mm)  "
              f"pole={base['omega']:.1f} rad/s, no controller")
    plt.xlabel("time (ms)")
    plt.ylabel("theta (deg)   negative = leaning back")
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(os.path.dirname(__file__), "fig_step.png"), dpi=130)
    plt.close()

    # ---- 图 2：V/θ 波特图 ----
    w = np.logspace(-1, 2, 400)
    wb, mag, ph = signal.bode(base["VTh"], w=w)
    fig, ax = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
    ax[0].semilogx(wb, mag, lw=1.6)
    ax[0].set_ylabel("|V/theta| (dB)")
    ax[0].grid(alpha=0.3, which="both")
    ax[0].set_title("Speed / Tilt  V(s)/Theta(s)  (low f: g/s)")
    ax[1].semilogx(wb, ph, lw=1.6)
    ax[1].set_ylabel("phase (deg)")
    ax[1].set_xlabel("omega (rad/s)")
    ax[1].grid(alpha=0.3, which="both")
    plt.tight_layout()
    plt.savefig(os.path.join(os.path.dirname(__file__), "fig_bode.png"), dpi=130)
    plt.close()

    # ---- 图 3：不稳定极点随 l 变化 ----
    ls = np.linspace(0.04, 0.16, 60)
    oms = [derive(x)["omega"] for x in ls]
    plt.figure(figsize=(6, 3.4))
    plt.plot(ls * 1000, oms, lw=1.8)
    plt.scatter([c * 1000 for c in cases], [derive(c)["omega"] for c in cases],
                s=18, zorder=3, color="tab:red")
    plt.xlabel("centre-of-mass height l (mm)")
    plt.ylabel("unstable pole (rad/s)")
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(os.path.dirname(__file__), "fig_pole.png"), dpi=130)
    plt.close()

    # ---- results.md ----
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "results.md"), "w", encoding="utf-8") as f:
        f.write("# 04-系统建模 计算结果\n\n")
        f.write(f"参数：M={M:.3f}kg，m={M_W:.3f}kg，R={R*1000:.2f}mm，"
                f"n={GEAR_N}，η={ETA_GEAR}，Kt={rows[0][1]['Kt']:.4e}N·m/A\n\n")
        f.write("| l (mm) | J (kg·m²) | 不稳定极点 ω (rad/s) | Kθ (rad/s²/A) | ωz (rad/s) | 等效 a/i (m/s²/A) |\n")
        f.write("|---|---|---|---|---|---|\n")
        for lc, r, ai in rows:
            f.write(f"| {lc*1000:.0f} | {r['J']:.3e} | {r['omega']:.2f} | "
                    f"{r['K_theta']:.2f} | {r['omega_z']:.2f} | {ai:.3f} |\n")
        f.write(f"\n## 传递函数（设计点 l={L_COM*1000:.0f}mm，规范形）\n\n")
        f.write(f"- Θ(s)/I(s) = {base['K_theta']:.2f} / (s² - {base['omega']:.2f}²)\n")
        f.write(f"- V(s)/Θ(s) = (g/s)·(1 - s²/{base['omega_z']:.2f}²)\n")
        f.write(f"- 原始多项式：Θ/I {fmt_tf(base['ThI'])}\n")
    print("已写 results.md、fig_step.png、fig_bode.png、fig_pole.png")


if __name__ == "__main__":
    main()
