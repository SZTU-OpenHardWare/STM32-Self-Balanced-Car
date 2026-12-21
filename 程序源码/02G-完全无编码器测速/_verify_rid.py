# -*- coding: utf-8 -*-
"""校验 02G 固件里保留的高频注入测电阻链路（02D 通路，平均模型，含20kHz电流环）。

不是电磁暂态级仿真，只核对：
  * 电流环 PI(Q12) + 500Hz ±360CCR 注入
  * ADC/RC 100us（1k×100nF）+ 中心差分逆滤波
  * 40点同步平均扣除 + 40点 RL 最小二乘
  * ResistanceEstimator_Sample 的 u/i 拍数对齐
左右真值取 2026-12-15 复测：R=2.65Ω/2.82Ω，L=2.173mH/2.264mH，Ts=50us。

运行：python _verify_rid.py
"""
import numpy as np
from scipy.linalg import expm

TS = 50e-6
R_TRUE = [2.65, 2.82]
L_TRUE = [2.173e-3, 2.26446e-3]
VBUS = 12.6
ARR = 3600
TAU_F = 100e-6
TAU_Q10 = 1024
L_Q8 = [(2173 * 256 + 50) // 100, (2264 * 256 + 50) // 100]
INJ = 360
PERIOD = 40
WARM = 400
CL_KP_Q12 = 2943
CL_KI_Q12 = 293
ADC_MA_PER_LSB = 16113 / 10000.0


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

    def reset(self):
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


def adc_mA(y_A):
    # ADC 零点 2048，1LSB=1.6113mA；模拟 12bit 量化与右移整数换算
    raw = int(round(y_A / 1.6113e-3)) + 2048
    raw = min(max(raw, 0), 4095)
    delta = raw - 2048
    return cdiv(delta * 16113, 10000)


class RId:
    def __init__(self):
        self.enable = True
        self.phase = 0
        self.warm = 0
        self.fill = 0
        self.y1 = [0, 0]
        self.y2 = [0, 0]
        self.xprev = [0, 0]
        self.ucarry = [0, 0]
        self.ubuf = [[0] * PERIOD for _ in range(2)]
        self.ibuf = [[0] * PERIOD for _ in range(2)]
        self.filt_q8 = [0, 0]
        self.filt_valid = [False, False]
        self.r_mohm = [-1, -1]
        self.ipp = [0, 0]
        self.count = 0

    def sample(self, act, prev_duty):
        use = self.ucarry[:]
        self.ucarry = list(prev_duty)
        x = [0, 0]
        if self.warm >= 2:
            for c in range(2):
                x[c] = self.y1[c] + ((TAU_Q10 * (act[c] - self.y2[c]) + 512) >> 10)
        self.y2 = self.y1[:]
        self.y1 = list(act)

        if self.warm >= WARM:
            for c in range(2):
                # 电压是区间平均，电流也要用同一区间的两端平均（而不是端点）
                self.ubuf[c][self.fill] = cdiv(use[c] * 7, 2)
                self.ibuf[c][self.fill] = (self.xprev[c] + x[c]) >> 1
            self.fill += 1
        if self.warm >= 2:
            self.xprev = x[:]
        if self.warm >= WARM and self.fill >= PERIOD:
            self.process_block()
            self.fill = 0
        if self.warm < WARM:
            self.warm += 1

    def process_block(self):
        for c in range(2):
            su = sum(self.ubuf[c])
            si = sum(self.ibuf[c])
            self.ipp[c] = max(self.ibuf[c]) - min(self.ibuf[c])
            num = 0
            den = 0
            for n in range(1, PERIOD - 1):
                ip = PERIOD * self.ibuf[c][n - 1] - si
                ic = PERIOD * self.ibuf[c][n] - si
                inx = PERIOD * self.ibuf[c][n + 1] - si
                uc = PERIOD * self.ubuf[c][n] - su
                di = inx - ip
                ldi = (L_Q8[c] * di) >> 8
                num += ic * (uc - ldi)
                den += ic * ic
            if den > 100000000:
                rm = cdiv(num * 1000, den)
                if 100 < rm < 20000:
                    if not self.filt_valid[c]:
                        self.filt_q8[c] = rm << 8
                        self.filt_valid[c] = True
                    else:
                        self.filt_q8[c] += cdiv((rm << 8) - self.filt_q8[c], 8)
                    r = (self.filt_q8[c] + 128) >> 8
                    self.r_mohm[c] = min(max(r, 0), 32767)
        self.count += 1


def main():
    plants = [Plant(R_TRUE[0], L_TRUE[0]), Plant(R_TRUE[1], L_TRUE[1])]
    pids = [PID(CL_KP_Q12, CL_KI_Q12), PID(CL_KP_Q12, CL_KI_Q12)]
    rid = RId()
    duty = [0, 0]  # 上一拍实际总CCR

    n_steps = int(0.20 / TS)
    for _ in range(n_steps):
        # 电流采样（RC后）-> 量化成 mA；右轮极性已由 ADC 层统一
        act = [adc_mA(plants[c].x[1]) for c in range(2)]

        # 固件顺序：先用上一拍 CurDuty 喂估计器，再算本拍 PI+注入
        rid.sample(act, duty)

        inj = INJ if rid.phase < PERIOD // 2 else -INJ
        rid.phase += 1
        if rid.phase >= PERIOD:
            rid.phase = 0

        new_duty = []
        for c in range(2):
            d = pids[c].compute(0, act[c]) + inj
            d = min(max(d, -ARR), ARR)
            new_duty.append(d)
        d = [[new_duty[0]], [new_duty[1]]]
        for c in range(2):
            plants[c].step(new_duty[c] * (VBUS / ARR))
        duty = new_duty

    print("固件定点链路（平均模型，20kHz电流环 + 500Hz 注入）")
    print("  R估计 L=%d mOhm  R=%d mOhm" % (rid.r_mohm[0], rid.r_mohm[1]))
    print("  真值 L=%d mOhm  R=%d mOhm" % (int(R_TRUE[0] * 1000), int(R_TRUE[1] * 1000)))
    print("  误差 L=%.2f%%  R=%.2f%%"
          % ((rid.r_mohm[0] / (R_TRUE[0] * 1000) - 1) * 100,
             (rid.r_mohm[1] / (R_TRUE[1] * 1000) - 1) * 100))
    print("  Ipp L=%d mA  R=%d mA, 2ms窗=%d" % (rid.ipp[0], rid.ipp[1], rid.count))
    print("  ADC/RC/逆滤波/同步平均/LS 全部按固件位宽与移位实现")


if __name__ == "__main__":
    main()
