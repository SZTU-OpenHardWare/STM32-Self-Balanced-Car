# -*- coding: utf-8 -*-
"""定点整数实现验证：完全按 MyPID_Compute 的 Q12 逻辑跑 20kHz"""
import numpy as np

R=2.15; tau_e=588e-6; tau_f=111e-6; V_CCR=0.0035; VMAX=12.6; TS=50e-6
QB=12; OUTMAX=3600

def run(KpQ, KiQ, ref_mA, T=0.03, detail=False):
    n=int(T/TS)
    a=np.exp(-TS/tau_e); b=np.exp(-TS/tau_f)
    i=0.0; iflt=0.0; Integ=0; u_prev=0.0
    y=np.zeros(n); us=np.zeros(n)
    for k in range(n):
        iflt = b*iflt + (1-b)*i
        Act = int(round(iflt*1000))          # mA，ADC 取整
        E = ref_mA - Act
        P = E*KpQ
        I_try = Integ + E*KiQ
        U = P + I_try
        OQ = OUTMAX<<QB
        if U > OQ:
            U = OQ
            if E>0: I_try=Integ
        elif U < -OQ:
            U = -OQ
            if E<0: I_try=Integ
        I_try = min(max(I_try,-OQ),OQ)
        Integ = I_try
        u = U/(1<<QB)                        # CCR
        u = min(max(u,-OUTMAX),OUTMAX)
        uu = u_prev; u_prev = u
        i = a*i + (1-a)*(uu*V_CCR/R)
        y[k]=i*1000; us[k]=uu
    return y,us

def report(name,KpQ,KiQ,ref,T=0.03):
    y,u=run(KpQ,KiQ,ref,T)
    n=len(y); t=np.arange(n)*TS*1e3
    ymax=y.max()
    os_=(ymax-ref)/ref*100
    idx=np.where(np.abs(y-ref)>0.02*ref)[0]
    t2=(idx[-1]+1)*TS*1e3 if len(idx) else 0
    idx1=np.where(np.abs(y-ref)>0.01*ref)[0]
    t1=(idx1[-1]+1)*TS*1e3 if len(idx1) else 0
    ss=y[-1]
    print(f"{name}: 峰值 {ymax:.1f}mA 过冲 {os_:+.2f}% 2%调节 {t2:.2f}ms 1%调节 {t1:.2f}ms 稳态 {ss:.1f}mA Uss {u[-1]:.0f}CCR")

print("=== 候选 fc=250Hz: KpQ=2844 KiQ=157 ===")
report("1A   ",2844,157,1000)
report("500mA",2844,157,500)
report("100mA",2844,157,100)
print("=== 原参数 fc=331Hz PM69.6: KpQ=2943 KiQ=293 ===")
report("1A   ",2943,293,1000)
print("=== 备选 fc=150Hz: KpQ=1713? 先算 ===")
for fc,Kp,Ki in [(150,1.464,1877),(200,1.948,2348),(250,2.430,2686),(300,2.907,2858)]:
    KpQ=round(Kp*4096/3.5); KiQ=round(Ki*50e-6*4096/3.5)
    print(f"fc={fc} Kp={Kp:.4f}V/A KpQ={KpQ} Ki={Ki:.0f} KiQ={KiQ} Ti={1e6*Kp/Ki:.0f}us")
    report(f"  1A  ",KpQ,KiQ,1000)
