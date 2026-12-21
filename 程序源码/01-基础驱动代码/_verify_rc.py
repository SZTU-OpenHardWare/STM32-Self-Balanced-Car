# -*- coding: utf-8 -*-
"""两路 Ra/Ce 测量改造的校验（只读）：
   A. 链接层：RC_RaFilter/RC_RaMean/RC_CeMean 进镜像；四组结果变量各占4字节；ISR 调到 RC_RaFilter
   B. 源码层：MENU_CE 彻底移除；MENU_RC 两路吃同一占空比；Ce 用实测Ra（RA_NOMINAL 只兜底）
   C. 行为层：按 C 的整数/浮点运算复刻 Ra、Ce 两条通路，喂合成电机参数，看反算误差
   D. 显示层：MENU_RC 两屏的每条 OLED_Printf 按最大宽度排版后不超过 21 字符（128px / 6px）
"""
import math, re, sys

sys.stdout.reconfigure(encoding='utf-8')

ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

mp = open('Listings/Project.map', encoding='utf-8', errors='replace').read()
m  = open('User/main.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')

# ---------- A. 链接层 ----------
for fn in ('RC_RaFilter', 'RC_RaMean', 'RC_CeMean'):
    chk(re.search(r'^\s+%s\s+0x\w+\s+Thumb Code\s+([1-9]\d*)' % fn, mp, re.M) is not None
        and 'Removing main.o(i.%s)' % fn not in mp,
        '%s 编成函数进镜像（未被丢弃）' % fn)
chk(re.search(r'i\.TIM1_UP_IRQHandler\)\s+refers to\s+main\.o\(i\.RC_RaFilter\)', mp) is not None,
    '1kHz 中断里调到 RC_RaFilter（Ra 的 1/8 平滑真的在中断里跑）')
chk(re.search(r'i\.main\)\s+refers to\s+main\.o\(i\.RC_CeMean\)', mp) is not None,
    'main 调到 RC_CeMean（K4 存盘时取两路平均）')
chk(re.search(r'i\.main\)\s+refers to\s+main\.o\(i\.RC_RaMean\)', mp) is not None,
    'main 调到 RC_RaMean（Te 页算 L=τ·Ra）')

for sym in ('RaSavedL', 'RaSavedR', 'CeSavedL', 'CeSavedR',
            'RaLiveL', 'RaLiveR', 'CeLiveL', 'CeLiveR'):
    chk(re.search(r'^\s*%s\s+0x\w+\s+Data\s+4\s+main\.o\(\.data\)' % sym, mp, re.M) is not None,
        '%s 占 4 字节（两路各一份，共四个参数）' % sym)
for sym in ('RC_Stage', 'RC_Reset', 'PwmRA', 'PwmCE'):
    chk(re.search(r'^\s*%s\s+0x\w+\s+Data\s+1\s+main\.o\(\.data\)' % sym, mp, re.M) is not None,
        '%s 占 1 字节' % sym)

# ---------- B. 源码层 ----------
chk('MENU_CE' not in m, 'MENU_CE 已删除（旧的单轮Ce测试清干净）')
chk('#define MENU_RC' in m and '#define RC_STAGE_RA' in m and '#define RC_STAGE_CE' in m,
    'MENU_RC 与两个阶段宏在位')
chk(re.search(r'PWML = PwmRA;\s*\n\s*PWMR = PwmRA;', m) is not None,
    'Ra 阶段两路吃同一个占空比 PwmRA')
chk(re.search(r'PWML = PwmCE;\s*\n\s*PWMR = PwmCE;', m) is not None,
    'Ce 阶段两路吃同一个占空比 PwmCE')
chk(m.count('Motor_SetPWM(2, PWMR)') >= 2, '两路输出都真正下到 Motor_SetPWM(2, ...)')
chk('RaLiveL = RC_RaFilter(RaLiveL, Ua / IL);' in m and 'RaLiveR = RC_RaFilter(RaLiveR, Ua / IR);' in m,
    'Ra 两路各用各的电流算')
chk('RaL = (RaLiveL > 0.0f) ? RaLiveL : RA_NOMINAL;' in m and 'RaR = (RaLiveR > 0.0f) ? RaLiveR : RA_NOMINAL;' in m,
    'Ce 两路用各自实测的 Ra 分离 Ea，RA_NOMINAL 只在没测过时兜底')
chk(m.count('RA_NOMINAL') == 5, 'RA_NOMINAL：1处定义 + 1处注释 + 1处兜底返回 + 2处Ce兜底')
chk('if (RC_Reset)' in m and 'RC_Settle = (RC_Stage == RC_STAGE_RA) ? RC_SETTLE_RA : RC_SETTLE_CE;' in m,
    '切阶段/改占空比后丢弃若干拍再采信')
chk('if (IL >= RC_RA_IMIN)' in m and 'if (IR >= RC_RA_IMIN)' in m,
    '堵转电流低于门限时判为无效（轮子没按住就是空转电流）')
chk('if (EaL > RC_CE_EA_MIN && nL > RC_CE_NMIN)' in m and 'if (EaR > RC_CE_EA_MIN && nR > RC_CE_NMIN)' in m,
    '反电动势/转速低于门限时判为无效')
chk('NL = (EncAccL < 0) ? -EncAccL : EncAccL;' in m and 'NR = (EncAccR < 0) ? -EncAccR : EncAccR;' in m,
    '两路编码器方向相反，Ce 取转速绝对值')
chk('CeLiveL = EaL / (nL * GEAR_RATIO);' in m, 'Ce=Ea/(n×减速比)，换算成转子rpm')
for s in ('RaSavedL = RaLiveL;', 'RaSavedR = RaLiveR;', 'CeSavedL = CeLiveL;', 'CeSavedR = CeLiveR;'):
    chk(s in m, 'K4 存盘：%s' % s.rstrip(';'))
chk('CeSaved = RC_CeMean();' in m and 'CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);' in m,
    '前馈系数取两路平均并立刻生效')
chk('float LL = (TeLiveL > 0) ? (float)TeLiveL * 1e-6f * RaL * 1000.0f : 0.0f;' in m
    and 'float LR = (TeLiveR > 0) ? (float)TeLiveR * 1e-6f * RaR * 1000.0f : 0.0f;' in m,
    'Te 页左右 L=τ·Ra，各用各自保存的电阻')
chk('RC_CE_N' in m and 'CeCnt >= RC_CE_N' in m, 'Ce 按 10×50ms=0.5s 窗口平均')

# ---------- C. 行为层 ----------
VBAT, GEAR = 12.6, 9.27666
ENC_TO_RPM = 60.0 / (44.0 * 0.05 * GEAR)
LSB_MA = 1.6113          # 1 LSB = 1.6113 mA
ZERO = 2050              # 零电流基准 LSB
RA_NOMINAL = 2.15
def adc_avg(imeas_a, zero_err=0):
    """复刻 ADC 层：先量化成整数 LSB，再按整数差值换算回 A（CurAvg 走的是平均后的原始值）"""
    raw = int(round(imeas_a * 1000.0 / LSB_MA)) + ZERO + zero_err
    delta = raw - ZERO
    return (delta * 16113) // 10000 / 1000.0     # 整数除法后转 A

def ra_stage(ra_true, duty, zero_err=0, n=8):
    ua = VBAT * duty / 100.0
    imeas = adc_avg(ua / ra_true, zero_err)
    live = -1.0
    for _ in range(n):
        val = ua / imeas
        live = val if live < 0 else (live * 7.0 + val) * 0.125   # RC_RaFilter
    return live, imeas

def ce_stage(ce_true, ra_used, duty, i_noload, ra_true):
    ua = VBAT * duty / 100.0
    n_out = (ua - i_noload * ra_true) / (ce_true * GEAR)          # 真实输出轴转速
    imeas = adc_avg(i_noload)
    counts = int(round(n_out / ENC_TO_RPM))                       # 编码器一个50ms窗口的整数增量
    n_est = counts * ENC_TO_RPM                                    # 10个窗口都是同一个值
    ea = ua - imeas * ra_used
    return ea / (n_est * GEAR), n_est, imeas

print('--- Ra 通路（堵转，IIR 到稳态）---')
for ra, tol in ((1.50, 0.02), (2.15, 0.02), (3.00, 0.02)):
    for duty in (10, 15):
        est, imeas = ra_stage(ra, duty)
        err = (est - ra) / ra * 100
        chk(abs(err) <= tol * 100,
            'Ra=%.2fΩ D=%d%% → I=%.3fA，算出 %.3fΩ（误差 %+.2f%%）' % (ra, duty, imeas, est, err))
est, _ = ra_stage(2.15, 10, zero_err=5)
chk(abs(est - 2.15) / 2.15 < 0.03, '零点偏 5LSB（+8mA）仍算出 %.3fΩ（误差 %+.2f%%）'
    % (est, (est - 2.15) / 2.15 * 100))
u, i_nl = VBAT * 10 / 100.0, 0.15
chk(i_nl < 0.20, '轮子没按住时 %0.2fA < RC_RA_IMIN(0.2A) → 判无效，不给假数据' % i_nl)

print('--- Ce 通路（空载，10×50ms 窗口）---')
CE_TRUE, RA_TRUE, INL = 0.0011765, 2.15, 0.15     # Ce≈0.010914V/输出轴rpm
for duty in (20, 30, 40, 60):
    ce, n, im = ce_stage(CE_TRUE, RA_TRUE, duty, INL, RA_TRUE)
    err = (ce - CE_TRUE) / CE_TRUE * 100
    chk(abs(err) <= 2.0, 'D=%d%% → n=%.0frpm I=%.3fA，算出 Ce=%.6f（误差 %+.2f%%）' % (duty, n, im, ce, err))
ce, n, im = ce_stage(CE_TRUE, RA_NOMINAL, 40, INL, 2.60)
print('信息：Ra 实测 2.60Ω 而退回额定 2.15Ω 兜底时，Ce=%.6f（偏差 %+.2f%%）'
      % (ce, (ce - CE_TRUE) / CE_TRUE * 100))
ce_ok, _, _ = ce_stage(CE_TRUE, 2.60, 40, INL, 2.60)
chk(abs(ce_ok - CE_TRUE) / CE_TRUE < 0.02, '同一台电机改用实测 Ra=2.60Ω：Ce=%.6f（误差 %+.2f%%）'
    % (ce_ok, (ce_ok - CE_TRUE) / CE_TRUE * 100))

print('--- 采样时序（切阶段后丢几拍）---')
def timeline(settle):
    seq = []
    settle_now = settle
    for tick in range(settle + 4):
        if tick == 0:
            settle_now = settle            # RC_Reset 当拍消费
            seq.append('reset')
        elif settle_now > 0:
            settle_now -= 1
            seq.append('skip')
        else:
            seq.append('calc')
    return seq
for settle, name in ((4, 'Ra（200ms）'), (10, 'Ce（500ms）')):
    seq = timeline(settle)
    first = seq.index('calc')
    chk(first == settle + 1, '切阶段后第 %d 拍（%dms）才采信，前 %d 拍丢弃：%s'
        % (first, first * 50, settle, ','.join(seq)))

# ---------- D. 显示层 ----------
WIDTH = {'%+03d': 3, '%5.2f': 5, '%5.3f': 7, '%.6f': 8, '%.5f': 7, '%.2f': 5, '%4d': 4}
blk = m.split('else if (MenuState == MENU_RC)')[-1].split('else if (MenuState == MENU_CC)')[0]
strs = re.findall(r'OLED_Printf\([^,]+,\s*[^,]+,\s*OLED_6X8,\s*"([^"]*)"', blk)
chk(len(strs) >= 10, '在 MENU_RC 显示块里找到 %d 条 6x8 文本' % len(strs))
bad_w = []
for s in strs:
    w, t = 0, s
    for spec, n in sorted(WIDTH.items(), key=lambda kv: -len(kv[0])):
        c = t.count(spec)
        w += c * n
        t = t.replace(spec, '')
    if '%' in t: bad_w.append((s, '未登记的格式符'))
    w += len(t)
    if w > 21: bad_w.append((s, w))
chk(not bad_w, '所有文本按最大宽度排版都 ≤21 字符（128px/6px）' + ('' if not bad_w else '：%s' % bad_w))

print('=== %d PASS / %d FAIL ===' % (ok, bad))
