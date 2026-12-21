# -*- coding: utf-8 -*-
"""删除 main.c 中遗留的 TC_Stop() 调用（Te 测试功能已从 CurrentLoop.c 移除，无实现）"""
import os, sys, shutil, hashlib
sys.stdout.reconfigure(encoding='utf-8')

PROJ = os.path.dirname(os.path.abspath(__file__))
TGT = os.path.join(PROJ, 'User', 'main.c')
BAK = os.path.join(PROJ, 'User', 'main.c.bak_tcfix')

# --- 备份（已存在则不覆盖）---
if os.path.exists(BAK):
    print('保留原回滚点（不覆盖）:', BAK)
else:
    shutil.copy2(TGT, BAK)
    print('已备份:', BAK)
print('改前 md5:', hashlib.md5(open(TGT, 'rb').read()).hexdigest())

# --- 读入并归一化换行 ---
raw = open(TGT, 'rb').read()
assert raw[:3] != b'\xef\xbb\xbf', 'main.c 带 BOM'
assert raw.count(b'\r\n') == raw.count(b'\n'), '行尾不纯'
text = raw.decode('utf-8').replace('\r\n', '\n')

OLD = '\tCurrentLoop_SetEnable(0);\t\t\t//再关电流环，主循环才拿回电机控制权\n' \
      '\tTC_Stop();\t\t\t\t\t\t\t//停掉Te测试的20kHz记录\n' \
      '\tTestPWM = 0;\n'
NEW = '\tCurrentLoop_SetEnable(0);\t\t\t//再关电流环，主循环才拿回电机控制权\n' \
      '\tTestPWM = 0;\n'

assert text.count(OLD) == 1, 'ANCHOR FAIL: 命中 %d 次' % text.count(OLD)
assert text.count('TC_Stop') == 1, 'TC_Stop 出现 %d 次（预期仅 1 次）' % text.count('TC_Stop')

text = text.replace(OLD, NEW)
assert 'TC_Stop' not in text, '删除后仍残留 TC_Stop'
assert text.count('\n') == raw.count(b'\r\n') - 1, '行数增量不符（预期 -1）'

out = text.replace('\n', '\r\n').encode('utf-8')
open(TGT, 'wb').write(out)
print('已写回，行数 %d -> %d' % (raw.count(b'\r\n'), out.count(b'\r\n')))
print('改后 md5:', hashlib.md5(out).hexdigest())
