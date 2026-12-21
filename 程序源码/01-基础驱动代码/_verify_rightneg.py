# -*- coding: utf-8 -*-
"""右轮极性修正的校验（只读，不改代码）：
   A. 链接层：新符号在镜像里、调用关系通
   B. 源码层：main.c 不再重复换算；ADC.c 内的取反语句在位
   C. 行为层：Python 复刻 ADC_RawToDeltaLSB / ADC_RawToCurrentmA，验证右轮取反与量纲
"""
import re, sys
sys.stdout.reconfigure(encoding='utf-8')

MAP = r'Listings/Project.map'
MAIN = r'User/main.c'
ADC = r'Hardware/ADC.c'

ok = 0
bad = 0
def chk(cond, msg):
    global ok, bad
    if cond:
        ok += 1; print('PASS', msg)
    else:
        bad += 1; print('FAIL', msg)

mp = open(MAP, encoding='utf-8', errors='replace').read()
m = open(MAIN, 'rb').read().decode('utf-8').replace('\r\n', '\n')
c = open(ADC, 'rb').read().decode('utf-8').replace('\r\n', '\n')

# ---------- A. 链接层 ----------
for sym in ('ADC_RawToDeltaLSB', 'ADC_RawToCurrentmA', 'ADC_RawToCurrentA', 'ADC_GetCurrentmA'):
    has = re.search(r'adc\.o\(i\.%s\)' % sym, mp) is not None
    rm = re.search(r'Removing adc\.o\(i\.%s\)' % sym, mp) is not None
    chk(has and not rm, 'ADC.o 内 %s 在镜像中（未被回收）' % sym)

chk(re.search(r'main\.o\([^)]*\)\s+refers to\s+adc\.o\(i\.ADC_RawToCurrentmA\)', mp) is not None,
    'main.o refers to adc.o(i.ADC_RawToCurrentmA)')
chk(re.search(r'main\.o\([^)]*\)\s+refers to\s+adc\.o\(i\.ADC_RawToCurrentA\)', mp) is not None,
    'main.o refers to adc.o(i.ADC_RawToCurrentA)')
chk(re.search(r'main\.o\([^)]*\)\s+refers to\s+adc\.o\(i\.ADC_RawToDeltaLSB\)', mp) is not None,
    'main.o refers to adc.o(i.ADC_RawToDeltaLSB)〔CAL界面DEV〕')
# 电流环走 ADC_GetCurrentmA，取反在其内部完成
chk(re.search(r'currentloop\.o\([^)]*\)\s+refers to\s+adc\.o\(i\.ADC_GetCurrentmA\)', mp) is not None,
    'currentloop.o refers to adc.o(i.ADC_GetCurrentmA)〔20kHz电流环〕')

# ---------- B. 源码层 ----------
chk(m.count('ADC_CURRENT_MA_PER_LSB_X10000') == 0, 'main.c 内不再直接做 LSB 换算（0 处）')
chk('if (Ch == ADC_CURRENT_RIGHT) {Delta = -Delta;}' in c, 'ADC.c 右轮"减零点后取反"语句在位')
chk(m.count('ADC_RawToCurrentA(') == 4, 'main.c 调用 ADC_RawToCurrentA 4 次（复位2 + ISR2）')
chk(m.count('ADC_RawToCurrentmA(') == 4, 'main.c 调用 ADC_RawToCurrentmA 4 次（复位2 + ISR2）')
chk(m.count('ADC_RawToDeltaLSB(') == 2, 'main.c 调用 ADC_RawToDeltaLSB 2 次（DEV 左/右）')
chk(m.count('ADC_CurrentZero[ADC_CURRENT_RIGHT]') == 1,
    'main.c 里右键零点只剩 ZRO 显示这一处（减零点已由 ADC 层统一）')
chk('ADC_SetZero(ADC_CURRENT_RIGHT, CurAvgRaw_R);' in m, '零点校准仍写入右键原始值（校准面未受影响）')

# ---------- C. 行为层（复刻 C 的整数运算：向零取整） ----------
MA_PER_LSB_X10000 = 16113
ZERO = 2048

def raw_to_delta(ch, raw, zero=ZERO):
    d = raw - zero
    return -d if ch == 1 else d            # 1 = RIGHT

def raw_to_mA(ch, raw, zero=ZERO):
    d = raw_to_delta(ch, raw, zero)
    q = abs(d * MA_PER_LSB_X10000) // 10000
    return q if d * MA_PER_LSB_X10000 >= 0 else -q

chk(raw_to_delta(0, 2148) == 100 and raw_to_delta(1, 2148) == -100,
    '同一原始值 2148：左 +100LSB / 右 -100LSB（取反生效）')
chk(raw_to_delta(0, 2048) == 0 and raw_to_delta(1, 2048) == 0, '零点处两轮都是 0')
chk(raw_to_delta(0, 1948) == -100 and raw_to_delta(1, 1948) == 100, '零点以下同样对称取反')
chk(raw_to_mA(0, 2148) == 161 and raw_to_mA(1, 2148) == -161, '100LSB → ±161mA（1LSB=1.6113mA）')
chk(raw_to_mA(1, 2048 + 620) == -999, '右轮 620LSB → -999mA（约 -1A）')
chk(raw_to_mA(0, 4095) == 3298 and raw_to_mA(1, 4095) == -3298, '满量程 ±3298mA，符合 ±3.3A')
chk(raw_to_delta(1, 2148, zero=2100) == -48, '零点改用运行时校准值 2100 后，右轮随之取反（-48）')
chk(raw_to_mA(1, 2048, zero=2100) == 83, '零点 2100、右轮读到 2048 → +83mA（符号随零点平移）')

# 两轮同向行驶时：左轮原始值高于零点、右轮原始值低于零点，取反后两轮读数同号同值
L_fwd, R_fwd = raw_to_mA(0, 2148), raw_to_mA(1, 1948)
chk(L_fwd > 0 and R_fwd > 0 and L_fwd == R_fwd,
    '★ 同向行驶（左 2148 / 右 1948）取反后两轮同为 +161mA')
chk(raw_to_mA(1, 1948) == -raw_to_mA(1, 2148), '右轮读数关于零点奇对称（取反不引入偏置）')

print('=== 汇总：%d PASS / %d FAIL ===' % (ok, bad))
