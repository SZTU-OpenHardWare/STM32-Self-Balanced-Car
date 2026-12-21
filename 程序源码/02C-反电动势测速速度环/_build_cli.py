# -*- coding: utf-8 -*-
"""命令行编译本工程，结果写入 _build_cli.log
   用法：python _build_cli.py        增量编译
         python _build_cli.py -r     全量重编（Rebuild），增量编译不刷新尺寸时用它
"""
import subprocess, os, sys
sys.stdout.reconfigure(encoding='utf-8')
UV4 = r'C:/Keil_v5/UV4/UV4.exe'
PROJ = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(PROJ, '_build_cli.log')
MODE = '-r' if '-r' in sys.argv else '-b'
r = subprocess.run([UV4, MODE, 'Project.uvprojx', '-j0', '-o', LOG], cwd=PROJ, capture_output=True)
print('returncode =', r.returncode, '(mode %s)' % MODE)
try:
    print(open(LOG, encoding='utf-8', errors='replace').read()[-3000:])
except FileNotFoundError:
    print('日志未生成')
