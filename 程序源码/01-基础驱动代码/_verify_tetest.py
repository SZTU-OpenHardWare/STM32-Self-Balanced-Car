# -*- coding: utf-8 -*-
"""Te Test 改造的校验（只读）：
   A. 链接层：TC_Start/TC_Stop/TC_Buf/TC_BufR/TC_Done 进镜像，main 能调到；TC_Analyze 未被丢弃
   B. 源码层：旧的 MENU_RA 单轮界面不存在；ISR 同拍施加阶跃+记第0点；Ce 已改用实测 Ra
   C. 行为层：用 C 相同的整数运算复刻 TC_Analyze，喂“电机+100us RC”的合成阶跃响应，
      先做100us逆滤波再测 τ；不再用5%门限找起点，起点固定为第0点

   注：2026-12-12 起 Ra 测量恢复，但改为 MENU_RC 两路同时测（见 _verify_rc.py），
       本脚本 B 段相应改成“没有 MENU_RA，Ra 由 MENU_RC 承担”。
"""
import math, re, sys

sys.stdout.reconfigure(encoding='utf-8')

ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

mp = open('Listings/Project.map', encoding='utf-8', errors='replace').read()
m = open('User/main.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
c = open('Hardware/CurrentLoop.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
h = open('Hardware/CurrentLoop.h', 'rb').read().decode('utf-8').replace('\r\n', '\n')

# ---------- A. 链接层 ----------
for sym in ('TC_Start', 'TC_Stop'):
    chk(re.search(r'currentloop\.o\(i\.%s\)' % sym, mp) is not None
        and re.search(r'Removing currentloop\.o\(i\.%s\)' % sym, mp) is None,
        'currentloop.o 内 %s 在镜像中' % sym)
chk('TC_Buf' in mp and 'currentloop.o(.bss)' in mp, 'TC_Buf 占用 .bss（400B 记录缓冲区）')
chk(re.search(r'TC_Buf\s+0x\w+\s+Data\s+400', mp) is not None, 'TC_Buf 尺寸 = 400B（200点×int16）')
chk('TC_BufR' in mp and re.search(r'TC_BufR\s+0x\w+\s+Data\s+400', mp) is not None,
    'TC_BufR 占用 .bss（右轮400B记录缓冲区）')
chk(re.search(r'main\.o\(i\.main\)\s+refers to\s+currentloop\.o\(i\.TC_Start\)', mp) is not None,
    'main 调到 TC_Start')
chk(re.search(r'main\.o\(i\.main\)\s+refers to\s+currentloop\.o\(i\.TC_Stop\)', mp) is not None,
    'main 调到 TC_Stop')
chk(re.search(r'main\.o\(i\.TC_Analyze\)\s+refers to\s+currentloop\.o\(\.bss\) for TC_Buf', mp) is not None,
    'TC_Analyze 直接读 TC_Buf（TC_BufR 与它同段，符号另检）')
chk(re.search(r'currentloop\.o\(i\.DMA1_Channel1_IRQHandler\)\s+refers to\s+motor\.o\(i\.Motor_SetPWM\)', mp) is not None,
    '20kHz 中断里调 Motor_SetPWM（同拍施加阶跃）')

# ---------- B. 源码层 ----------
chk('MENU_RA' not in m and 'Case MENU_CE' not in m and 'MENU_RC' in m,
    'main.c 无旧的单轮 Ra/Ce 界面，Ra 由 MENU_RC 两路同时测')
chk(m.count('RA_NOMINAL') == 5, 'RA_NOMINAL：1处定义 + 4处使用（Ce 与 Te 页的兜底）')
chk('#define TC_LAG_US' in m and '#define TC_ISS_MIN' in m, '门限与延迟宏在位')
chk('#define TC_RC_US' in m and 'TC_RC_US * Diff' in m and '2 * CL_TS_US' in m,
    'Te 分析前按 100us RC 做中心逆滤波')
chk('for (k = TC_SETTLE_FROM; k < TC_BUF_LEN; k ++)' in m, 'Iss 取 160~199 号样本（8~10ms）')
chk('(int32_t)Iss * 632 / 1000' in m, '门限 = Iss×632/1000（即63.2%）')
chk('Te -= TC_LAG_US;' in m, '扣除阶跃施加延迟 22us')
chk('if (TC_Req)' in c and 'TC_Buf[0]  = CurL;' in c and 'TC_BufR[0] = CurR;' in c,
    'ISR：第0点=左右轮阶跃前电流')
chk('Motor_SetPWM(1, TC_PWM);' in c and 'Motor_SetPWM(2, TC_PWM);' in c,
    'ISR：左右轮同时施加同一阶跃')
chk('TC_Idx = 1;' in c, 'ISR：第0点之后从1开始记')
chk('TC_Done = 1;' in c, 'ISR：录满置完成标志')
chk(h.count('#define TC_BUF_LEN') == 1 and 'extern volatile int16_t TC_Buf' in h
    and 'extern volatile int16_t TC_BufR' in h, 'TC_BUF_LEN/左右缓冲在头文件声明一次')
chk('TC_AnalyzeOne(TC_Buf,  &IssLiveL)' in m and 'TC_AnalyzeOne(TC_BufR, &IssLiveR)' in m,
    'main 分别分析左右两路')

# ---------- C. 行为层 ----------
TS, LAG, BUF, SET = 50, 22, 200, 160
RC_US = 100
LAG_S, SAMP = 21.6, 28.3

def cdiv(a, b):
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q

def cascade(t, tau_m, tau_f, Iss):
    """电机一阶 + RC 一阶，阶跃响应；t 为阶跃后时间。"""
    if t <= 0: return 0.0
    if abs(tau_m - tau_f) < 1e-9:
        return Iss * (1 - (1 + t / tau_m) * math.exp(-t / tau_m))
    return Iss * (1 - (tau_m * math.exp(-t / tau_m)
                       - tau_f * math.exp(-t / tau_f)) / (tau_m - tau_f))

def sim(tau, Iss, dn=0):
    """20kHz采样，记录的电流已经过100us RC滤波。"""
    v = []
    for n in range(BUF):
        t = -LAG_S if n == 0 else (n - 1) * TS + SAMP
        v.append(int(round(cascade(t, tau, RC_US, Iss) + dn)))
    return v

def inverse(v):
    """与 C 相同：x[k]=y[k]+100/100*(y[k+1]-y[k-1])，端点保留。"""
    x = v[:]
    for k in range(1, BUF - 1):
        x[k] = v[k] + cdiv(RC_US * (v[k + 1] - v[k - 1]), 2 * TS)
    return x

def analyze(v0):
    v = inverse(v0)
    Iss = sum(v[SET:BUF]) // (BUF - SET)
    if Iss < 100: return None, Iss
    Thr = Iss * 632 // 1000
    k63 = 0
    for k in range(1, BUF):				# 第0点阶跃前，第1点阶跃后
        if v[k] >= Thr: k63 = k; break
    if k63 == 0: return None, Iss
    Te = (k63 - 1) * TS					# 不再用5%门限扣起点
    if v[k63] > v[k63 - 1]:
        Te += cdiv((Thr - v[k63 - 1]) * TS, v[k63] - v[k63 - 1])
    Te -= LAG
    if Te < 5 or Te > (BUF - 4) * TS: return None, Iss
    return Te, Iss

for tau, tol in ((100, 0.07), (200, 0.03), (500, 0.03), (588, 0.03), (874, 0.03), (1000, 0.03)):
    Te, Iss = analyze(sim(tau, 1150))
    chk(Te is not None and abs(Te - tau) / tau <= tol,
        '合成(电机+100us RC) τ=%dus → 测出 %s us（Iss=%d mA，误差 %.1f%%）'
        % (tau, Te, Iss, (Te - tau) / tau * 100 if Te else float('nan')))
chk(analyze(sim(200, 60))[0] is None, 'Iss=60mA（占空比太小）时判为无效，不显示假数据')

print('=== %d PASS / %d FAIL ===' % (ok, bad))
