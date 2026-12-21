# -*- coding: utf-8 -*-
"""位置环等价性核对：老项目(项目10, 60mm轮) vs 本车(项目6, 65mm轮)

老项目（User/main.c + User/MyPID.c）:
    PosErr_um += (SpeedCmd - Speed_AVG) * 125 / 9      # 1LSB=0.001kph -> 13.889um/50ms
    PosErr_mm  = PosErr_um / 1000
    PropOut    = Kp(200) * Kp_Scale(100) * E / 100     # 单位 0.01角度LSB
    ErrorDiff  = Kd(150) * (E - Eprev)                 # 单位 0.01角度LSB
    Output     = PropOut + ErrorInt(0) + ErrorDiff     限幅 182000
    角度指令    = Output / 100                          # 角度LSB

本车（Balance.c PositionLoop_Update）:
    PosErr_um += (SpdRef - SpdAct) * 174254 >> 10       # 1rpm -> 170.17um/50ms
    u  = (2000 * E) >> 12                              # 角度LSB，Kp=0.488（老项目 2.000 的 1/4）
    u += (1500 * (E - Eprev)) >> 12                    # 角度LSB，Kd=0.366
    限幅 1820                                           # 角度LSB

结论：Kp、Kd 都是老项目的 1/4（0.488/2.000 = 0.244、0.366/1.500 = 0.244），
      Kd/Kp = 0.75 与老项目 150/200 完全同比例，所以本车输出恒为老项目的约 1/4。
      12-11 四次微调的定稿值；代价是 Kp<0.5 后整 mm 截断，死区约 ±2mm。
"""

import math

# --- 位置增量系数 ---
old_um_per_lsb = 125 / 9            # 0.001kph 在 50ms 内的位移 (um)
new_um_per_rpm = math.pi * 65 / 60 * 0.05 * 1000   # 1rpm 输出轴在 50ms 内的位移 (um)
print("老项目 1LSB(0.001kph) -> %.4f um/50ms" % old_um_per_lsb)
print("本车   1rpm           -> %.4f um/50ms" % new_um_per_rpm)
print("本车 Q10 定标         -> %d (= %.4f um)" % (round(new_um_per_rpm * 1024), new_um_per_rpm * 1024))
print()

# --- 增益 ---
old_kp_scale = 100 - 0 // 6000      # |E|<=500mm 时整除恒为 0，scale=100
old_kp_eff = 200 * old_kp_scale / 100 / 100     # 角度LSB / mm
old_kd_eff = 150 / 100                          # 角度LSB / mm(dE)
new_kp_eff = 2000 / 4096
new_kd_eff = 1500 / 4096
print("老项目 Kp = %.3f 角度LSB/mm, Kd = %.3f 角度LSB/mm" % (old_kp_eff, old_kd_eff))
print("本车   Kp = %.3f 角度LSB/mm, Kd = %.3f 角度LSB/mm（Kd/Kp = %.2f）" % (new_kp_eff, new_kd_eff, new_kd_eff/new_kp_eff))
print()

print("%8s %10s %12s %12s %8s" % ("E(mm)", "dE(mm)", "老项目(LSB)", "本车(LSB)", "差值"))
for E, dE in [(1, 0), (5, 0), (10, 0), (50, 0), (100, 0), (200, 0), (500, 0),
              (100, 10), (100, -10), (500, 100), (500, -100)]:
    # 老项目：0.01角度LSB 单位，最后 /100
    old_raw = 200 * old_kp_scale * E / 100 + 150 * dE
    old_raw = max(-182000, min(182000, old_raw))
    old_out = old_raw / 100
    # 本车：Q12 整数
    u = (2000 * E) >> 12
    u += (1500 * dE) >> 12
    u = max(-1820, min(1820, u))
    print("%8d %10d %12.2f %12d %8.2f" % (E, dE, old_out, u, u - old_out))
