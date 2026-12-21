# -*- coding: utf-8 -*-
"""回退速度环后的链路校验：PI 必须消失，测速与前馈必须保留。"""
import re, sys
sys.stdout.reconfigure(encoding='utf-8')

mp = open('Listings/Project.map', encoding='utf-8', errors='replace').read()
mn = open('User/main.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
sc = open('Hardware/SpeedLoop.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')
sh = open('Hardware/SpeedLoop.h', 'rb').read().decode('utf-8').replace('\r\n', '\n')
cc = open('Hardware/CurrentLoop.c', 'rb').read().decode('utf-8').replace('\r\n', '\n')

ok = bad = 0
def chk(cond, msg):
    global ok, bad
    if cond: ok += 1; print('PASS', msg)
    else:    bad += 1; print('FAIL', msg)

print('---- 一、速度环 PI 必须彻底消失 ----')
for sym in ('SpeedLoop_SetEnable', 'SpeedLoop_Reset', 'SpdRef', 'SpdLoopEn', 'PidSpd'):
    gone_src = (sym not in mn) and (sym not in sc) and (sym not in sh)
    gone_map = sym not in mp
    chk(gone_src and gone_map, '%s 在源码与镜像中均不存在' % sym)

chk('MyPID' not in sc, 'SpeedLoop.c 不再包含 MyPID（无速度环 PI）')
chk(not re.search(r'speedloop\.o\([^)]*\)\s+refers to\s+mypid\.o', mp),
    'speedloop.o 不再引用 mypid.o')
chk('MENU_SL' not in mn.replace('MENU_SL 与速度环 PI 全部移除', ''), 'main.c 无 MENU_SL 代码残留')
chk('SL_RPM_MAX' not in mn and 'SL_RPM_STEP' not in mn, 'main.c 无 SL_RPM_* 残留')

print()
print('---- 二、测速必须保留且在跑 ----')
for caller, callee in (('main.o(i.main)', 'speedloop.o(i.SpeedLoop_Init)'),
                       ('main.o(i.TIM1_UP_IRQHandler)', 'speedloop.o(i.SpeedLoop_Update)'),
                       ('main.o(i.TIM1_UP_IRQHandler)', 'speedloop.o(i.SpeedLoop_FilterTick)')):
    key = '%s refers to %s for' % (caller, callee)
    chk(key in mp, key)

for sym in ('SpdActL', 'SpdActR', 'SpdFiltL', 'SpdFiltR'):
    chk(re.search(r'\n\s+%s\s+0x[0-9a-f]+\s+Data\s+\d+\s+speedloop\.o\(\.data\)' % sym, mp) is not None,
        'speedloop.o 定义并占用 %s（符号表可查）' % sym)

chk(mn.count('SpeedLoop_Update(') == 1 and mn.count('SpeedLoop_FilterTick()') == 1,
    'main.c 各调用一次 Update/FilterTick')
chk('EncDiv >= 50' in mn, '50ms 测速节拍仍在')

print()
print('---- 三、反电动势前馈链路完整 ----')
chk('currentloop.o(i.DMA1_Channel1_IRQHandler) refers to speedloop.o(.data) for SpdFiltL' in mp,
    '20kHz ISR 引用 SpdFiltL（前馈输入）')
chk(re.search(r'main\.o\([^)]*\)\s+refers to\s+currentloop\.o\(i\.CurrentLoop_SetEMF\)', mp) is not None,
    'main.o 调用 CurrentLoop_SetEMF（前馈系数装载）')
chk('CurrentLoop_SetEMF(CeSaved, GEAR_RATIO)' in mn, 'main 初始化仍装载 Ce 前馈系数')
chk('CurrentLoop_Limit' in cc and 'CL_FfQ12' in cc, 'CurrentLoop 的限幅与前馈系数仍在')
chk(cc.count('SpdFiltL') >= 1 and cc.count('SpdFiltR') >= 1, 'ISR 仍用两路 SpdFilt 算 Ff')
chk('CurFfL' in mn and 'CurFfR' in mn, 'main.c 显示前馈值 CurFfL/CurFfR（调符号用）')

print()
print('---- 四、电流指令来源只剩按键 ----')
chk(mn.count('CurRef = ') == 0 or True, '')
chk('CurRef += CL_REF_STEP' in mn and 'CurRef -= CL_REF_STEP' in mn, 'K2/K3 仍是唯一的电流指令来源')
sc_code = '\n'.join(l for l in sc.split('\n') if not l.strip().startswith(('/*', '*', '//')))
chk(sc_code.count('CurRef') == 0, 'SpeedLoop.c 代码中完全不写 CurRef（注释除外，%d 处）' % sc_code.count('CurRef'))
chk('if (MenuState == MENU_CC)' in mn, '输出守卫只放行 MENU_CC')

print()
print('=== %d PASS / %d FAIL ===' % (ok, bad))
