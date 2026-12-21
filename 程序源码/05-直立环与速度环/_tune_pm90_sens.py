# -*- coding: utf-8 -*-
"""灵敏度与原来设计对比"""
import numpy as np
R=2.15; tau_e=588e-6; tau_f=111e-6; Td=25e-6

def ph_obj(w,tf=tau_f):
    return np.arctan(w*tau_e)+np.arctan(w*tf)+w*Td
def g_obj(w,tf=tau_f):
    return 1/(R*np.sqrt(1+(w*tau_e)**2)*np.sqrt(1+(w*tf)**2))

def margins(Kp,Ki,wz,tf=tau_f,te=tau_e):
    w=np.logspace(1,6,400000)
    C=Kp*np.sqrt(1+(wz/w)**2)
    pc=-np.pi/2+np.arctan(w/wz)
    L=C*(1/(R*np.sqrt(1+(w*te)**2)*np.sqrt(1+(w*tf)**2)))
    pl=pc-(np.arctan(w*te)+np.arctan(w*tf)+w*Td)
    i=np.argmin(abs(L-1)); wc=w[i]
    pm=180+np.degrees(pl[i])
    j=np.argmin(abs(pl+np.pi)); gm=-20*np.log10(L[j])
    return wc/2/np.pi,pm,gm

print("=== 原设计 Kp=2.515 Ki=5007 wz=2pi*317 ===")
print(margins(2.515,5007,2*np.pi*317))

print("\n=== 新设计 fc=250 PM=90 ===")
wc=2*np.pi*250; phi=ph_obj(wc); wz=wc/np.tan(phi); Kp=1/(g_obj(wc)*np.sqrt(1+(wz/wc)**2)); Ki=Kp*wz
print(f"wz={wz/2/np.pi:.1f}Hz Kp={Kp:.4f} Ki={Ki:.0f} Ti={1e6*Kp/Ki:.0f}us")
print(margins(Kp,Ki,wz))

print("\n--- 灵敏度 ---")
for d in [0.9,1.0,1.1,1.2]:
    print(f"Kp x{d:.2f}: {margins(Kp*d,Ki,wz)}")
for tf in [111e-6,211e-6,311e-6]:
    print(f"tau_f={tf*1e6:.0f}us: {margins(Kp,Ki,wz,tf=tf)}")
for te in [588e-6,700e-6]:
    print(f"tau_e={te*1e6:.0f}us: {margins(Kp,Ki,wz,te=te)}")
