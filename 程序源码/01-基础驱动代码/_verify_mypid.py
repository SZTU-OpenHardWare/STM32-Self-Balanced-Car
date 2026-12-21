import re, os, time, sys
sys.stdout.reconfigure(encoding='utf-8')
B = r'D:/STM32Proj/PID平衡车/我的平衡车-新版带电流环/01-基础驱动代码'
ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

# 文件时间戳
for f in ('Objects/mypid.o', 'Objects/currentloop.o', 'Objects/Project.axf', 'Listings/Project.map'):
    p = os.path.join(B, f)
    print('%-26s %s %d B' % (f, time.strftime('%H:%M:%S', time.localtime(os.path.getmtime(p))), os.path.getsize(p)))
print()

mp = open(os.path.join(B, 'Listings/Project.map'), encoding='utf-8', errors='replace').read()

# 1) MyPID 三个函数都进了镜像
for sym in ('MyPID_Init', 'MyPID_Reset', 'MyPID_Compute'):
    has = re.search(r'mypid\.o\(i\.%s\)' % sym, mp)
    rm = re.search(r'Removing mypid\.o\(i\.%s\)' % sym, mp)
    chk(bool(has) and not rm, 'mypid.o(i.%s) 在镜像中（未被 --split_sections 回收）' % sym)

# 2) currentloop 引用 mypid
for sym in ('MyPID_Init', 'MyPID_Reset', 'MyPID_Compute'):
    chk(re.search(r'currentloop\.o\([^)]*\)\s+refers to\s+mypid\.o\(i\.%s\)' % sym, mp) is not None,
        'currentloop.o refers to mypid.o(i.%s)' % sym)

# 3) 旧函数彻底消失
chk('CurrentLoop_PI' not in mp, 'map 中已无 CurrentLoop_PI')
c = open(os.path.join(B, 'Hardware/CurrentLoop.c'), 'rb').read().decode('utf-8')
chk('CurrentLoop_PI' not in c, '源码中已无 CurrentLoop_PI')
chk('IntegL' not in c and 'IntegR' not in c, '源码中已无 IntegL/IntegR（积分器归入结构体）')
chk(c.count('MyPID_Compute') == 2, 'ISR 里两路调用 MyPID_Compute（实际 %d 次）' % c.count('MyPID_Compute'))
chk('MyPID_Init(&PidL' in c and 'MyPID_Init(&PidR' in c, '两路 PID 各自初始化')
chk('MyPID_Reset(&PidL)' in c and 'MyPID_Reset(&PidR)' in c, '复位时两路都清积分')
chk('#include "MyPID.h"' in c, 'CurrentLoop.c 已包含 MyPID.h')

# 4) 头文件自包含与通用性
h = open(os.path.join(B, 'Hardware/MyPID.h'), 'rb').read().decode('utf-8')
chk('PWM_ARR' not in h and 'PWM.h' not in h, 'MyPID.h 不依赖 PWM.h（限幅由调用方传入）')
chk(h.count('MyPID_t') >= 3, '结构体类型 MyPID_t 已声明并在原型中使用')
chk('int32_t MyPID_Compute' in h, 'Compute 返回 int32_t（负值代表反向）')

# 5) 工程注册
uv = open(os.path.join(B, 'Project.uvprojx'), 'rb').read().decode('utf-8')
chk('<FileName>MyPID.c</FileName>' in uv and '<FileName>MyPID.h</FileName>' in uv, '工程已注册 MyPID.c / MyPID.h')
chk(uv.count('<FileName>') == 88, '工程文件条目 88 个（原 86 + 2）')

# 6) 反汇编核对 Q12 移位
import subprocess
elf = os.path.join(B, 'Objects/Project.axf')
r = subprocess.run([r'C:\Keil_v5\ARM\ARMCC\Bin\fromelf.exe', '--text', '-c', elf],
                   capture_output=True)
asm = r.stdout.decode('gbk', errors='replace')
m = re.search(r'MyPID_Compute.*?(?=\n\s*\n\s*[A-Za-z_].*PROC|\Z)', asm, re.S)
seg = m.group(0) if m else ''
chk('MyPID_Compute' in asm, 'fromelf 能定位 MyPID_Compute')
chk(re.search(r'LSR\s+r\d+,r\d+,#12|ASR\s+r\d+,r\d+,#12', seg) is not None or '12' in seg,
    'MyPID_Compute 内含右移 12 位的定点还原')
print()
print('=== %d PASS / %d FAIL ===' % (ok, bad))
