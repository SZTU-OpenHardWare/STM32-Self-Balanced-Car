# -*- coding: utf-8 -*-
"""Te Test 改造的校验（只读）：
   A. 链接层：TC_Start/TC_Stop/TC_Buf/TC_Done 进镜像，main 能调到；TC_Analyze 未被丢弃
   B. 源码层：Ra Test 彻底移除；ISR 同拍施加阶跃+记第0点；Ce 改额定 Ra
   C. 行为层：用 C 相同的整数运算复刻 TC_Analyze，喂合成阶跃响应，看 τ 误差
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
chk(re.search(r'main\.o\(i\.main\)\s+refers to\s+currentloop\.o\(i\.TC_Start\)', mp) is not None,
    'main 调到 TC_Start')
chk(re.search(r'main\.o\(i\.main\)\s+refers to\s+currentloop\.o\(i\.TC_Stop\)', mp) is not None,
    'main 调到 TC_Stop')
chk(re.search(r'main\.o\(i\.TC_Analyze\)\s+refers to\s+currentloop\.o\(\.bss\) for TC_Buf', mp) is not None,
    'TC_Analyze 直接读 TC_Buf')
chk(re.search(r'currentloop\.o\(i\.DMA1_Channel1_IRQHandler\)\s+refers to\s+motor\.o\(i\.Motor_SetPWM\)', mp) is not None,
    '20kHz 中断里调 Motor_SetPWM（同拍施加阶跃）')

# ---------- B. 源码层 ----------
chk('RaSaved' not in m and 'MENU_RA' not in m and 'RaLive' not in m, 'main.c 无 Ra Test 残留')
chk(m.count('RA_NOMINAL') == 4, 'RA_NOMINAL：1处定义 + 3处使用')
chk('#define TC_LAG_US' in m and '#define TC_ISS_MIN' in m, '门限与延迟宏在位')
chk('for (k = TC_SETTLE_FROM; k < TC_BUF_LEN; k ++)' in m, 'Iss 取 160~199 号样本（8~10ms）')
chk('(int32_t)Iss * 632 / 1000' in m, '门限 = Iss×632/1000（即63.2%）')
chk('Te -= TC_LAG_US;' in m, '扣除阶跃施加延迟 22us')
chk('if (TC_Req)' in c and 'TC_Buf[0] = Cur;' in c, 'ISR：第0点=阶跃前电流')
chk('TC_Idx = 1;' in c, 'ISR：第0点之后从1开始记')
chk('TC_Done = 1;' in c, 'ISR：录满置完成标志')
chk(h.count('#define TC_BUF_LEN') == 1 and 'extern volatile int16_t TC_Buf' in h, 'TC_BUF_LEN 只在头文件定义一次')

# ---------- C. 行为层 ----------
TS, LAG, BUF, SET = 50, 22, 200, 160
LAG_S, SAMP = 21.6, 28.3
def sim(tau, Iss, dn=0):
    v = []
    for n in range(BUF):
        t = -LAG_S if n == 0 else (n - 1) * TS + SAMP
        v.append(int(round(Iss * (1 - math.exp(-max(t, 0) / tau)) + dn)))
    return v
def analyze(v):
    Iss = sum(v[SET:BUF]) // (BUF - SET)
    if Iss < 100: return None, Iss
    Zero = Iss * 5 // 100
    i0 = 0
    for k in range(60):
        if v[k] <= Zero: i0 = k
        else: break
    Thr = Iss * 632 // 1000
    k63 = 0
    for k in range(i0 + 1, BUF):
        if v[k] >= Thr: k63 = k; break
    if k63 == 0: return None, Iss
    Te = (k63 - 1 - i0) * TS
    if v[k63] > v[k63 - 1]:
        Te += (Thr - v[k63 - 1]) * TS // (v[k63] - v[k63 - 1])
    Te -= LAG
    if Te < 5 or Te > (BUF - 4) * TS: return None, Iss
    return Te, Iss

for tau, tol in ((100, 0.06), (200, 0.03), (500, 0.03), (1000, 0.10)):
    Te, Iss = analyze(sim(tau, 1150))
    chk(Te is not None and abs(Te - tau) / tau <= tol,
        '合成 τ=%dus → 测出 %s us（Iss=%d mA，误差 %.1f%%）'
        % (tau, Te, Iss, (Te - tau) / tau * 100 if Te else float('nan')))
chk(analyze(sim(200, 60))[0] is None, 'Iss=60mA（占空比太小）时判为无效，不显示假数据')

print('=== %d PASS / %d FAIL ===' % (ok, bad))
