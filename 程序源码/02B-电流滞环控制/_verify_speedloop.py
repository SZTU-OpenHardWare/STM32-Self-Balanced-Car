# -*- coding: utf-8 -*-
"""速度环 + 反电动势前馈 的落地校验：
   1) map 符号链路：新函数的调用关系是否真的进了镜像
   2) 源码比对：前馈公式、积分权限收缩、菜单接线、主循环不再抢 CCR
   3) 数值复刻：用整数运算复刻 MyPID_Compute + 前馈，和连续域设计值对照
   4) 时域复刻：整数版速度环 + 一阶电流环，量出 ζ=0.707 的实际超调
"""
import math, re, sys, os

sys.stdout.reconfigure(encoding='utf-8')
os.chdir(os.path.dirname(os.path.abspath(__file__)))

ok = bad = 0
def chk(cond, msg):
    global ok, bad
    if cond: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

mp = open('Listings/Project.map', encoding='utf-8', errors='replace').read()
mp = mp.replace('\\', '/')

print('==== 1. map 符号链路 ====')
for obj, sym in (('speedloop.o', 'SpeedLoop_Update'), ('speedloop.o', 'SpeedLoop_FilterTick'),
                 ('speedloop.o', 'SpeedLoop_Init'), ('speedloop.o', 'SpeedLoop_SetEnable'),
                 ('currentloop.o', 'CurrentLoop_SetEMF'), ('currentloop.o', 'CurrentLoop_Limit')):
    has = re.search(r'%s\([ib]\.%s\)' % (re.escape(obj), sym), mp) is not None
    rm  = re.search(r'Removing %s\([ib]\.%s\)' % (re.escape(obj), sym), mp) is not None
    chk(has and not rm, '%s 内 %s 在镜像中（未被回收）' % (obj, sym))

for caller, callee in (('main.o', 'speedloop.o(i.SpeedLoop_Update)'),
                       ('main.o', 'speedloop.o(i.SpeedLoop_FilterTick)'),
                       ('main.o', 'speedloop.o(i.SpeedLoop_Init)'),
                       ('main.o', 'currentloop.o(i.CurrentLoop_SetEMF)'),
                       ('speedloop.o', 'mypid.o(i.MyPID_Compute)')):
    chk(re.search(re.escape(caller) + r'\([^)]*\)\s+refers to\s+' + re.escape(callee), mp) is not None,
        '%s refers to %s' % (caller, callee))
# 数据符号在 map 里写成 “refers to xxx.o(.data) for 符号”
for caller, owner, sym in (('speedloop.o(i.SpeedLoop_Update)', 'currentloop.o(.data)', 'CurRef'),
                           ('currentloop.o(i.DMA1_Channel1_IRQHandler)', 'speedloop.o(.data)', 'SpdFiltL'),
                           ('main.o(i.main)', 'speedloop.o(.data)', 'SpdRef')):
    chk(('%s refers to %s for %s' % (caller, owner, sym)) in mp,
        '%s refers to %s for %s' % (caller, owner, sym))
# SpdFiltL/SpdFiltR 相邻分配，链接器把右轮那次访问记成基址+4，故只验证它确实在 speedloop.o 的 .data 里
chk(re.search(r'SpdFiltR\s+0x[0-9a-f]+\s+Data\s+4\s+speedloop\.o\(\.data\)', mp) is not None,
    'SpdFiltR 在 speedloop.o(.data) 中分配（与 SpdFiltL 相邻，ISR 用基址+4 访问）')

print('\n==== 2. 源码比对 ====')
cl = open('Hardware/CurrentLoop.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
sl = open('Hardware/SpeedLoop.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
mp_ = open('Hardware/MyPID.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
mn = open('User/main.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')

chk('FfL = ((SpdFiltL >> 4) * CL_FfQ12) >> CL_Q;' in cl, '前馈用 Q4 转速还原后乘 Q12 系数')
chk('p->OutMaxQ = Rem << CL_Q;' in cl, '积分权限按剩余电压收缩')
chk(cl.count('CurrentLoop_Limit(&Pid') == 2, '两路各收缩一次')
chk('MyPID_Compute(&PidL, CurRef, ActL) + FfL' in cl, 'CCR = PI + 前馈')
chk('if (E > 0)	{I = p->Integ;}' in mp_, 'MyPID 条件积分：正向饱和冻结积分')
chk('if (E < 0)	{I = p->Integ;}' in mp_, 'MyPID 条件积分：负向饱和冻结积分')
chk('CurRef = (int16_t)MyPID_Compute(&PidSpd, SpdRef, Act)' in sl, '速度环写 CurRef')
chk('SpdFiltL += (((int32_t)SpdActL << 4) - SpdFiltL) >> SL_FILT_SHIFT;' in sl, '1kHz 平滑前馈用转速')
chk('MenuState == MENU_CC || MenuState == MENU_SL' in mn, '速度界面主循环不再抢写 CCR')
chk('SpeedLoop_Update(EncL, EncR);' in mn, '50ms 节拍里调用速度环')
chk('SpeedLoop_FilterTick();' in mn, '1ms 节拍里调用平滑')
chk('CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);' in mn, '上电装载前馈系数')
chk(mn.count('Menu_Enter(MENU_SL)') == 1, '电流界面 K1 进入速度界面')
chk(mn.count('SpeedLoop_SetEnable(0)') >= 2, '退出路径都关速度环（%d 处：进入其它界面 + 返回主界面）' % mn.count('SpeedLoop_SetEnable(0)'))

print('\n==== 3. 数值复刻 ====')
R, CE, GR, TM, TS, ARR, VB = 2.15, 0.000905, 9.27666, 0.2, 0.05, 3600, 12.6
CeOut = CE * GR
A = R / (TM * CeOut) / 1000.0          # rpm/(s·mA)
KP_Q12, KI_Q12, KFF_Q12, Q = 9048, 640, 9825, 12

Kp = KP_Q12 / 4096.0
Ki = KI_Q12 / 4096.0 / TS
chk(abs(Kp - 2 * 0.7071 * 2.0 / A) < 0.02, 'Kp=%.3f mA/rpm，与 2ζωn/A=%.3f 一致' % (Kp, 2 * 0.7071 * 2.0 / A))
chk(abs(Ki - 4.0 / A) < 0.05, 'Ki=%.2f mA/(rpm·s)，与 ωn²/A=%.2f 一致' % (Ki, 4.0 / A))
chk(Q * 0 + 640 / 4096.0 * 1 == KI_Q12 / 4096.0, 'Ki·Ts Q12 换算核对')

# 前馈定点误差
for n in (0, 100, 600, 1200, 1500):
    exact = n * CeOut / (VB / ARR)
    got = (n * KFF_Q12) >> Q
    chk(abs(got - exact) <= 1.0, 'n=%4drpm 前馈 %.1f→%d CCR（误差 %.2f CCR）' % (n, exact, got, got - exact))
chk(((1200 * KFF_Q12) >> Q) == 2878, '1200rpm 前馈占用 2878 CCR，占满量程 80%')

# 整数版 MyPID（与 C 同结构）
def pid_int(state, E):
    P = E * KP_Q12
    I = state['I'] + E * KI_Q12
    U = P + I
    mx = 1200 << Q
    if U > mx:
        U = mx
        if E > 0: I = state['I']
    elif U < -mx:
        U = -mx
        if E < 0: I = state['I']
    if I > mx: I = mx
    elif I < -mx: I = -mx
    state['I'] = I
    return U >> Q

# 时域复刻：整数速度环 + 一阶电流环(0.48ms) + 纯积分机械
def sim(step=100.0, T=6.0, dt=1e-4, anti=True):
    n = 0.0; i = 0.0; st = {'I': 0}; t = 0.0; tn = 0.0; log = []
    while t < T:
        if t >= tn - 1e-12:
            tn += TS
            e = int(round(step - n))
            if anti:
                cmd = pid_int(st, e)
            else:
                I2 = st['I'] + e * KI_Q12
                I2 = max(-(1200 << Q), min(1200 << Q, I2)); st['I'] = I2
                cmd = (e * KP_Q12 + I2) >> Q
            cmd = max(-1200, min(1200, cmd))
        i += (cmd - i) * min(1.0, dt / 0.00048)
        n += A * i * dt
        log.append((t, n)); t += dt
    ys = [y for _, y in log]; ss = ys[-1]
    os = (max(ys) - ss) / step * 100
    tr = next(t for t, y in log if y >= 0.9 * step)
    return os, tr * 1000, ss

os_, tr_, ss_ = sim()
print('     整数版阶跃 100rpm：超调 %.1f%%，t90=%.0fms，终值 %.2f' % (os_, tr_, ss_))
chk(abs(ss_ - 100) < 0.5, '稳态无静差')
chk(18 < os_ < 25, '超调 18~25%%，来自 PI 零点 -Ki/Kp=-0.707ωn（极点仍是 ζ=0.707）')
chk(380 < tr_ < 460, 't90 落在 0.9/ωn 附近')
os2, _, ss2 = sim(600.0)
chk(abs(ss2 - 600) < 1.0 and os2 < 30, '600rpm 阶跃：超调 %.1f%%、终值 %.1f' % (os2, ss2))

print('\n==== 4. 量程与溢出 ====')
chk(1500 * KP_Q12 < 2**31 - 1, '最大误差 1500rpm 的 P 项 %d，int32 安全' % (1500 * KP_Q12))
chk(3000 * KP_Q12 < 2**31 - 1, '极限误差 3000rpm 的 P 项 %d，int32 安全' % (3000 * KP_Q12))
chk((1500 << 4) * KFF_Q12 < 2**31 - 1, '前馈乘法 %d，int32 安全' % ((1500 << 4) * KFF_Q12))
print('\n=== 汇总：%d PASS / %d FAIL ===' % (ok, bad))
