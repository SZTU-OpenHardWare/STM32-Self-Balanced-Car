# -*- coding: utf-8 -*-
"""02D 高频注入修正转速工程的结构与公式校验。

检查：
  * 速度界面是否同时显示编码器 / EMF+HF / 相对误差
  * 编码器为 0 时相对误差是否不除零
  * 速度反馈是否只用 EMF+HF（不再使用编码器融合）
  * 速度控制是否开 R 注入，R 是否在线进入 EMF 公式
  * 2ms 同步平均的电压/电流是否用于 EMF 测速
  * 编译是否 0 Error，关键符号是否进镜像
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))

ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c:
        ok += 1; print('PASS', msg)
    else:
        bad += 1; print('FAIL', msg)

def read(p):
    with open(os.path.join(ROOT, p), encoding='utf-8', errors='replace') as f:
        return f.read()

main = read('User/main.c')
cl = read('Hardware/CurrentLoop.c')
motor = read('Hardware/Motor.c')
mh = read('Hardware/Motor.h')
sl = read('Hardware/SpeedLoop.c')
slh = read('Hardware/SpeedLoop.h')
log = read('_build_cli.log')
mp = read('Listings/Project.map')
serial = read('Hardware/Serial.c')

# ---------- 编译 ----------
m = re.search(r'(\d+) Error\(s\), (\d+) Warning\(s\)', log)
chk(m is not None and m.group(1) == '0' and m.group(2) == '0',
    '02D 编译：%s Error / %s Warning' % (m.group(1) if m else '?', m.group(2) if m else '?'))
for sym in ('GetSpeed_FromEMF_Avg', 'RId_BackgroundTask', 'SpeedLoop_Update',
            'SpeedLoop_EncoderUpdate'):
    chk(sym in mp, '%s 在镜像 map 中' % sym)

# ---------- 速度反馈只用 EMF ----------
chk('SpdBias' not in sl and 'SpdRem' not in sl and 'SL_FUSE' not in sl,
    '速度环已删除互补融合偏置/融合P')
chk('ActL = (SpdFiltL + 8) >> 4;' in sl and 'ActR = (SpdFiltR + 8) >> 4;' in sl,
    'SpdAct 直接取 EMF 8ms 平滑值')
chk('EncSpdL =' in sl and 'EncSpdR =' in sl,
    '编码器转速仍单独计算，供显示/对比')
chk('SpdActL = (int16_t)ActL;' in sl, 'SpdAct 不再混入编码器')

# ---------- 10ms 速度环节拍；PID 系数不缩放 ----------
chk(re.search(r'#define\s+SL_TS_MS\s+10\b', slh) is not None,
    '速度环周期 SL_TS_MS = 10ms')
chk(re.search(r'#define\s+SL_ENC_TS_MS\s+50\b', slh) is not None,
    '编码器仍按 50ms 窗口：SL_ENC_TS_MS=50')
chk(re.search(r'#define\s+SL_ENC_TO_RPM_Q12\s+12042\b', slh) is not None,
    '编码器换算按 50ms 窗口：SL_ENC_TO_RPM_Q12=12042')
chk(re.search(r'#define\s+SL_KP_Q12\s+12000\b', sl) is not None and
    re.search(r'#define\s+SL_KI_Q12\s+12880\b', sl) is not None,
    '当前整定 PID：Kp_Q12=12000，Ki_Q12=12880，改周期后未缩放')
chk('if (EncDiv >= SL_ENC_TS_MS)' in main and
    'SpeedLoop_EncoderUpdate(EncL, EncR);' in main,
    '主循环每50ms读编码器并调用 SpeedLoop_EncoderUpdate')
chk('if (SpdDiv >= SL_TS_MS)' in main and 'SpeedLoop_Update();' in main,
    '主循环每10ms调用速度环 SpeedLoop_Update')

# ---------- R 注入进入速度界面 ----------
m2 = re.search(r'else if \(State == MENU_SPD_CTRL\)\s*\{\s*RId_SetEnable\(1\);', main, re.S)
chk(m2 is not None, '进入速度控制时 RId_SetEnable(1)，500Hz 注入常开')
# 进入速度控制时速度环使能、电流环使能
chk('CurrentLoop_SetEnable(1);' in main and 'SpeedLoop_SetEnable(1);' in main,
    '速度界面同时使能电流环与速度环')
chk('RId_BackgroundTask();' in main, '1ms 中断末尾调用 RId 后台任务')
chk('GetSpeed_FromEMF(1, CurInst_L)' not in main and
    'GetSpeed_FromEMF(2, CurInst_R)' not in main,
    '1ms 中断已不再用瞬时电流直接算 EMF')
chk('GetSpeed_FromEMF_Avg(1, (int16_t)(SumUL / RID_PERIOD_N)' in cl and
    'GetSpeed_FromEMF_Avg(2, (int16_t)(SumUR / RID_PERIOD_N)' in cl,
    'R 后台用 2ms 平均 U/I 和在线 R 更新 EMF 转速')
chk('SumIL / RID_PERIOD_N' in cl and 'SumIR / RID_PERIOD_N' in cl,
    'EMF 电流取 2ms 同步平均（扣 500Hz 注入）')
chk('GetSpeed_FromEMF_Avg' in mh and 'GetSpeed_FromEMF_Avg' in motor,
    'Motor.c/.h 提供平均电压/电流 + 在线 R 的 EMF 测速接口')
chk('if (RaMohm <= 0)' in motor, 'R 无效时退回冷态 Ra 宏')

# ---------- 显示与除零保护 ----------
for s in ('EncRPM', 'EMF+HF', 'Err%', 'R mOhm'):
    chk(s in main, '速度界面显示字段：%s' % s)
chk('if (Ref == 0)' in main, '相对误差函数有 Ref==0 保护')
chk('ErrL = RelErrPct(EncSpdL, SpdActL, &ValidL);' in main,
    '相对误差以编码器为分母、EMF+HF 为被减数')
chk('L  --' in main and 'R  --' in main, '编码器为0时误差显示 --')
chk('Serial_SendScope(EncSpdL, SpdActL, ValidL ? ErrL : 0,' in main,
    '串口示波帧：编码器 / EMF+HF / 相对误差%')
chk(all(('Serial_PutFixed4(p, %s)' % v) in serial
        for v in ('EncL', 'EmfL', 'ErrL', 'EncR', 'EmfR', 'ErrR')),
    '串口帧实际发出左右各三列（6列）')

# ---------- 公式行为 ----------
def emf_avg(UmV, ImA, RaMohm, CeUv):
    if RaMohm <= 0:
        RaMohm = 2650
    drop = int(ImA * RaMohm / 1000)
    return int((UmV - drop) * 1000 / CeUv)

# 左轮 1000rpm、I=0.5A、R=2.65Ω；U = E + I*R = 9.648V + 1.325V = 10.973V
chk(emf_avg(10973, 500, 2650, 9648) == 1000, 'EMF 平均测速：1000rpm/0.5A/2.65Ω → 1000rpm')
chk(emf_avg(10973, 500, -1, 9648) == 1000, 'R 无效时退回冷态宏仍得 1000rpm')
chk(emf_avg(12600, 0, 2820, 9926) == 1269, '右轮空载 12.6V 无压降 → 1269rpm（Ce=9926）')

def rel_err(ref, est):
    if ref == 0:
        return None
    den = abs(ref)
    e = int((est - ref) * 100 / den)
    return max(-9999, min(9999, e))

chk(rel_err(0, 100) is None, '编码器为0时相对误差函数返回无效（不除零）')
chk(rel_err(1000, 1050) == 5, '相对误差：1000→1050 得 +5%')
chk(rel_err(-1000, -1050) == -5, '倒车：-1000→-1050（EMF更负）得 -5%')

print('=== %d PASS / %d FAIL ===' % (ok, bad))
sys.exit(1 if bad else 0)
