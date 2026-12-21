# -*- coding: utf-8 -*-
"""
电流环 PM=90deg 整定：扫穿越频率，解零点与 Kp，再离散时域仿真验证
对象: G(s)=1/[R(1+tau_e s)], 反馈滤波 tau_f, 延迟 Td
控制器: C(s)=Kp(1+wz/s)
"""
import numpy as np

R      = 2.15           # ohm
tau_e  = 588e-6         # 电枢时间常数
tau_f  = 111e-6         # 反馈滤波
Td     = 25e-6          # 补偿延迟
V_CCR  = 0.0035         # V per CCR
VMAX   = 12.6
TS     = 50e-6          # 20kHz

def phase_obj(w):
    return np.arctan(w*tau_e) + np.arctan(w*tau_f) + w*Td   # rad (滞后)

def gain_obj(w):
    return 1.0/(R*np.sqrt(1+(w*tau_e)**2)*np.sqrt(1+(w*tau_f)**2))

def design(fc, pm_deg=90.0):
    wc = 2*np.pi*fc
    phi = phase_obj(wc)                    # 需要的零点超前角
    if phi <= 1e-6:
        return None
    wz = wc/np.tan(phi)                    # atan(wc/wz)=phi
    # |C| = Kp*sqrt(1+(wz/wc)^2) ,  |C|*|G| = 1
    Kp = 1.0/(gain_obj(wc)*np.sqrt(1+(wz/wc)**2))
    Ki = Kp*wz
    return Kp, Ki, wz, wc

def margins(Kp, Ki, wz):
    w = np.logspace(0, 6, 200000)
    C = Kp*np.sqrt(1+(wz/w)**2)
    pc = -np.pi/2 + np.arctan(w/wz)
    L = C*gain_obj(w)
    pl = pc - phase_obj(w)
    # 穿越
    i = np.argmin(np.abs(L-1.0))
    wc = w[i]
    pm = 180 + np.degrees(pl[i])
    # 增益裕度：相位 = -180 处
    j = np.argmin(np.abs(pl+np.pi))
    gm = -20*np.log10(max(L[j],1e-12))
    return wc/(2*np.pi), pm, gm

def sim_step(Kp, Ki, amp=1.0, T=0.02, sat=True):
    """离散仿真：ZOH 对象 + 反馈滤波 + 1 拍延迟 + 条件抗饱和 PI"""
    n = int(T/TS)
    a = np.exp(-TS/tau_e)
    b = np.exp(-TS/tau_f)
    i = 0.0; iflt = 0.0; I = 0.0
    u_prev = 0.0
    y = np.zeros(n)
    err_prev = 0.0
    for k in range(n):
        # 采样（滤波后）
        iflt = b*iflt + (1-b)*i
        e = amp - iflt
        P = Kp*e
        I_try = I + Ki*TS*e
        U = P + I_try
        if sat:
            if U > VMAX:
                U = VMAX
                if e > 0: I_try = I
            elif U < -VMAX:
                U = -VMAX
                if e < 0: I_try = I
            I_try = min(max(I_try, -VMAX), VMAX)
        I = I_try
        u = U
        # 一拍延迟
        uu = u_prev
        u_prev = u
        # 对象 ZOH
        i = a*i + (1-a)*(uu/R)
        y[k] = i
    return y

print("fc[Hz]  Kp[V/A]  Ki[1/s]  wz[Hz]  wc_real[Hz]  PM[deg]  GM[dB]  overshoot  t2pct[ms]")
rows = []
for fc in [80,100,120,140,150,160,180,200,220,250,300,350,400]:
    d = design(fc)
    if d is None: continue
    Kp, Ki, wz, wc = d
    wcr, pm, gm = margins(Kp, Ki, wz)
    y = sim_step(Kp, Ki)
    os_ = (y.max()-1)*100
    # 2% 调节时间
    idx = np.where(np.abs(y-1) > 0.02)[0]
    ts = (idx[-1]+1)*TS*1e3 if len(idx) else 0
    rows.append((fc,Kp,Ki,wz,pm,gm,os_,ts))
    print(f"{fc:6.0f}  {Kp:7.3f}  {Ki:8.0f}  {wz/(2*np.pi):7.1f}  {wcr:9.1f}  {pm:7.1f}  {gm:7.1f}  {os_:8.2f}%  {ts:7.2f}")
