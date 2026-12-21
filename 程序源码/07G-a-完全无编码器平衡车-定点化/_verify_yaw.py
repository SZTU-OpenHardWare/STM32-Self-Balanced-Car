# -*- coding: utf-8 -*-
"""07D 偏航角速度环核对脚本

两件事：
1. 穷举核对 YawRate_FromGyro() 的定点换算（全 int16 输入），
   确认误差不超过 0.05°/s（即 0.5 个内部单位）。
2. 用与固件一致的 Q12 整数控制器，仿真一阶偏航对象，
   给出 tkp=0.200 / tki=0.002 的阶跃响应指标。
   ★ 对象增益 0.5°/s per mA、时间常数 0.2s 是估值（轮距与绕 Z 惯量未实测），
     所以这里只用来判断"增益量级是否合理"，不作为实车性能承诺。

运行：python _verify_yaw.py
"""
import sys

sys.stdout.reconfigure(encoding='utf-8')

# ---- 与 Balance.h / main.c 一致的参数 ----
BAL_YAW_SIGN = -1
NUM, DEN = 7, 80            # 1 陀螺LSB = 7/80 个 0.1°/s
KP_Q12, KI_Q12 = 819, 8     # tkp=0.200, tki=0.002（1ms 环）
OUT_MAX = 600               # BAL_YAW_CUR_MAX, mA
Q = 12


def yaw_from_gyro(raw):
    """逐字复刻 C 的整数除法（向零截断）与四舍五入"""
    g = BAL_YAW_SIGN * raw
    if g >= 0:
        return (g * NUM + DEN // 2) // DEN
    return -((-g * NUM + DEN // 2) // DEN)


def check_conversion():
    worst80 = 0              # 误差×80，用整数精确比较
    worst_raw = 0
    for raw in range(-32768, 32768):
        got = yaw_from_gyro(raw)
        err80 = abs(got * DEN - BAL_YAW_SIGN * raw * NUM)
        if err80 > worst80:
            worst80, worst_raw = err80, raw
        assert got == -yaw_from_gyro(-raw), "奇对称性被破坏"
    worst = worst80 / DEN
    print("1) 换算穷举：输入 65536 点")
    print("   最大误差 %.4f 个 0.1°/s = %.4f°/s（raw=%d）" % (worst, worst / 10, worst_raw))
    print("   raw +32767 / -32767 → %d / %d（%+.1f / %+.1f °/s）" %
          (yaw_from_gyro(32767), yaw_from_gyro(-32767),
           yaw_from_gyro(32767) / 10, yaw_from_gyro(-32767) / 10))
    assert worst80 <= DEN // 2, "换算误差超过半个单位"


def pid_step(state, ref, act):
    """复刻 MyPID_Compute（Kd=0），返回 (输出 mA, 新积分状态)"""
    e = ref - act
    p = e * KP_Q12
    i = state + e * KI_Q12
    u = p + i
    out_max_q = OUT_MAX << Q
    if u > out_max_q:
        u = out_max_q
        if e > 0:
            i = state
    elif u < -out_max_q:
        u = -out_max_q
        if e < 0:
            i = state
    i = max(-out_max_q, min(out_max_q, i))
    return u >> Q, i


def sim(plant_gain_dps_per_mA, tau, target_dps, bias_dps=0.0, seconds=6.0):
    """plant_gain：°/s per mA；tau：一阶对象时间常数 s"""
    dt = 0.001
    gain_units = plant_gain_dps_per_mA * 10.0      # 0.1°/s per mA
    yaw = 0.0                                       # 真值，0.1°/s
    yawf = 0.0                                      # 2ms 低通后的测量值，1ms 采样
    integ = 0
    ref = int(round(target_dps * 10))
    hist = []
    for _ in range(int(seconds / dt)):
        out, integ = pid_step(integ, ref, int(round(yawf)))
        # 一阶对象：τ·dy/dt = -y + G·u；再加一个常值零偏/扰动
        yaw += (-yaw + gain_units * out) * dt / tau
        yawf += (yaw + bias_dps * 10.0 - yawf) * dt / 0.002
        hist.append((yaw, out, integ))
    return hist


def metrics(hist, target_dps, dt=0.001):
    ref = target_dps * 10.0
    ys = [h[0] for h in hist]
    peak = max(ys)
    overshoot = (peak - ref) / ref * 100.0 if ref else 0.0
    # 2% 调节时间（到达后不再离开 ±2% 带）
    settle = None
    band = 0.02 * abs(ref)
    for k in range(len(ys) - 1, -1, -1):
        if abs(ys[k] - ref) > band:
            settle = (k + 1) * dt
            break
    if settle is None:
        settle = 0.0
    # 10%~90% 上升时间
    lo, hi = 0.1 * ref, 0.9 * ref
    t10 = t90 = None
    for k, y in enumerate(ys):
        if t10 is None and y >= lo:
            t10 = k * dt
        if t90 is None and y >= hi:
            t90 = k * dt
            break
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else float('nan')
    # 稳态误差（最后 0.5s 均值）
    ss = sum(ys[-500:]) / 500.0
    return overshoot, settle, rise, ss - ref


if __name__ == "__main__":
    check_conversion()

    print("\n2) 阶跃仿真：目标 60.0°/s，τ=0.2s，1ms 环，测量 τ=2ms")
    print("   plant      overshoot   2% settle   rise(10-90)   稳态误差")
    for g in (0.3, 0.5, 1.0):
        h = sim(g, 0.2, 60.0)
        os_, st, rt, ess = metrics(h, 60.0, 0.001)
        print("   %.1f°/s/mA  %6.1f%%     %5.2fs      %5.1fms      %+6.2f°/s" %
              (g, os_, st, rt * 1000, ess / 10))

    print("\n3) 零偏抑制：目标 0°/s，plant=0.5°/s/mA")
    for bias, tag in ((0.5, "未校准（测量 +0.5°/s 零偏）"),
                      (0.0, "已校准（GZ 零偏已减掉）")):
        h = sim(0.5, 0.2, 0.0, bias_dps=bias, seconds=4.0)
        tail = [x[0] for x in h[-500:]]
        print("   %s：实测 %+0.3f°/s，末拍差动电流 %+d mA" %
              (tag, sum(tail) / len(tail) / 10, h[-1][1]))
    print("   ★ 积分只能把\"测量值\"拉回 0：若 GZ 零偏没标定，车会以 -bias")
    print("     的角速度缓慢自转，所以 Att_StartCalib() 必须把 GZ 一起校准。")
