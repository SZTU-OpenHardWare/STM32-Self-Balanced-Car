# -*- coding: utf-8 -*-
"""02C 六列示波帧的校验：
   A. 源码层：Serial_SendScope 六个形参、按顺序拼六列；main 传的是那六路速度
   B. 数值层：复刻 Serial_PutFixed4 与拼帧，检查帧样例、长度上界与缓冲区容量
   C. 时序层：一帧在 9600 8N1 下的线上时间必须小于发送节拍 SER_PERIOD_MS
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
PROJ = os.path.dirname(os.path.abspath(__file__))

ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

def read(*parts):
    return open(os.path.join(PROJ, *parts), 'rb').read().decode('utf-8', 'replace').replace('\r\n', '\n')

sl = read('Hardware', 'Serial.c')
sh = read('Hardware', 'Serial.h')
m  = read('User', 'main.c')
sp = read('Hardware', 'SpeedLoop.c')
sph = read('Hardware', 'SpeedLoop.h')

# ---------------- A. 源码层 ----------------
chk('uint8_t Serial_SendScope(int16_t EmfL, int16_t EncL, int16_t FuseL,\n'
    '                         int16_t EmfR, int16_t EncR, int16_t FuseR)' in sl,
    'Serial_SendScope 是六个形参（左EMF/左编码器/左融合/右EMF/右编码器/右融合）')
cols = re.findall(r'p = Serial_PutFixed4\(p, (\w+)\)', sl)
chk(cols == ['EmfL', 'EncL', 'FuseL', 'EmfR', 'EncR', 'FuseR'],
    '拼帧顺序 = %s' % '/'.join(cols))
chk("p = Serial_TxFrame;" in sl and "Serial_TxLen = Len;" in sl and "Serial_TxIdx = 0;" in sl,
    '仍是 TXE 中断逐字节发送（先置进度再置长度）')

chk('#define SER_PERIOD_MS\t45' in m, 'main.c：发送节拍 SER_PERIOD_MS = 45ms（22Hz）')
call = re.search(r'Serial_SendScope\((.*?)\)\)', m, re.S)
chk(call is not None and '(int16_t)(SpdFiltL >> 4)' in call.group(1)
    and 'EncSpdL, SpdActL' in call.group(1)
    and '(int16_t)(SpdFiltR >> 4)' in call.group(1)
    and 'EncSpdR, SpdActR' in call.group(1),
    'main.c：传入 左EMF(SpdFiltL>>4)/左编码器(EncSpdL)/左融合(SpdActL)/右三路')
chk('volatile int16_t EncSpdL, EncSpdR;' in sp and 'EncSpdL = (int16_t)((EncQ4L + 8) >> 4);' in sp,
    'SpeedLoop.c：融合里把编码器转速单独存进 EncSpdL/R')
chk('extern volatile int16_t EncSpdL, EncSpdR;' in sph, 'SpeedLoop.h：EncSpdL/R 已对外声明')
chk('EncSpdL = 0;' in sp, 'SpeedLoop_Init 把 EncSpdL/R 清零')

# ---------------- B. 数值层 ----------------
def put_fixed4(v):
    """复刻 Serial_PutFixed4：定宽4、符号占一位、零补在符号后面（-5 → -005）"""
    sign = '-' if v < 0 else ''
    digits = str(abs(v))
    wid = len(sign) + len(digits)
    return sign + '0' * max(0, 4 - wid) + digits

for v, want in ((100, '0100'), (-5, '-005'), (1200, '1200'), (-1200, '-1200'), (0, '0000')):
    chk(put_fixed4(v) == want, '定宽列 %d → %s' % (v, put_fixed4(v)))

def frame(vals):
    return '[plot,' + ','.join(put_fixed4(v) for v in vals) + ']'

f = frame([900, 900, 900, 900, 900, 900])
print('  典型帧：%s  （%d 字节）' % (f, len(f)))
chk(len(f) == 36, '典型帧 36 字节')
chk(f.count(',') == 6 and f.startswith('[plot,') and f.endswith(']'), '六列、plot 前缀、方括号结尾')

worst = frame([1729, -1729, 1729, -1729, 1729, -1729])
print('  极端帧：%s  （%d 字节）' % (worst, len(worst)))
chk(len(worst) <= 42, '极端帧 %d 字节 ≤ 42（估算上界）' % len(worst))
chk(len(worst) < 64, '最长帧仍小于 SER_TX_LEN=64，缓冲不会溢出')

# ---------------- C. 时序层 ----------------
BYTE_MS = 10.0 * 1000 / 9600          # 9600 8N1：1 字节 10 位
chk(len(f) * BYTE_MS < 45, '典型帧线上 %.1fms < 45ms 节拍' % (len(f) * BYTE_MS))
chk(len(worst) * BYTE_MS < 45, '极端帧线上 %.1fms < 45ms 节拍（不会连帧被丢）' % (len(worst) * BYTE_MS))

print('=== %d PASS / %d FAIL ===' % (ok, bad))
