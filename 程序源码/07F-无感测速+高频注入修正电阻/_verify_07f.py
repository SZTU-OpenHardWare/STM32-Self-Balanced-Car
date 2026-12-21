# -*- coding: utf-8 -*-
"""07F 无感测速 + 高频注入修正电阻 的结构校验。

检查：
  * 7E 的无感速度链是否保留：无编码器、EMF τ=8ms、速度环 50ms
  * 02D 的高频注入 R 估计是否迁移：500Hz 注入、2ms 平均、在线 R 进 EMF
  * 注入是否在速度/直立界面打开，且电流环关闭时撤掉
  * 冷态 R/L/Ce 是否与 02D 一致
  * 构建结果和关键符号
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
clh = read('Hardware/CurrentLoop.h')
re_c = read('Hardware/ResistanceEstimator.c')
re_h = read('Hardware/ResistanceEstimator.h')
motor = read('Hardware/Motor.c')
mh = read('Hardware/Motor.h')
sl = read('Hardware/SpeedLoop.c')
slh = read('Hardware/SpeedLoop.h')
so = read('Hardware/SpeedObserver.c')
soh = read('Hardware/SpeedObserver.h')
log = read('_build_cli.log')
mp = read('Listings/Project.map')

# ---------- 编译与符号 ----------
m = re.search(r'(\d+) Error\(s\), (\d+) Warning\(s\)', log)
chk(m is not None and m.group(1) == '0' and m.group(2) == '1',
    '07F 编译：%s Error / %s Warning（应为既有 Omega01）'
    % (m.group(1) if m else '?', m.group(2) if m else '?'))
for sym in ('RId_BackgroundTask', 'RId_SetEnable', 'InvFilter_CurrentSample',
            'Add_HFItoCCR', 'SpeedObserver_UpdateEMF', 'SpeedObserver_FilterTick',
            'SpeedObserver_Update', 'SpeedLoop_Update'):
    chk(sym in mp, '%s 在镜像 map 中' % sym)

# ---------- 冷态参数沿用 02D ----------
for mac, want in (('EMF_RA_MOHM_L', 2650), ('EMF_RA_MOHM_R', 2820),
                  ('EMF_CE_UV_PER_RPM_L', 9648), ('EMF_CE_UV_PER_RPM_R', 9926),
                  ('EMF_TE_US_L', 820), ('EMF_TE_US_R', 803),
                  ('EMF_L_UH_L', 2173), ('EMF_L_UH_R', 2264),
                  ('EMF_VBUS_MV', 12600)):
    chk(re.search(r'#define\s+%s\s+%s\b' % (mac, want), mh) is not None,
        '%s = %s（沿用02D）' % (mac, want))

# ---------- 7E 无感速度链保留 ----------
chk('Encoder_Init()' not in main and 'Encoder_Get(' not in main,
    '没有重新引入编码器')
chk(re.search(r'#define\s+SL_TS_MS\s+50\b', slh) is not None,
    '速度环仍 50ms')
chk(re.search(r'#define\s+SL_KP_Q12\s+5000\b', sl) is not None and
    re.search(r'#define\s+SL_KI_Q12\s+600\b', sl) is not None,
    '速度环 PID 保持 7E 的 5000/600')
chk(re.search(r'#define\s+SL_FILT_SHIFT\s+3\b', so) is not None,
    'EMF 低通在 SpeedObserver 中仍 τ=8ms（SL_FILT_SHIFT=3）')
chk('SpeedLoop_Update();' in main and 'SpeedObserver_FilterTick();' in main and
    'SpeedObserver_Update();' in main,
    '主中断调度 SpeedObserver 滤波/50ms更新和 SpeedLoop PI')
chk('SpdActL = (int16_t)((SpdFiltL + 8) >> 4);' in so and 'EncSpd' not in so,
    '测速与8ms平滑都在 SpeedObserver')
chk('EmfSpd' not in sl and 'SpdFilt' not in sl and 'SpeedLoop_FilterTick' not in sl,
    'SpeedLoop 不再含测速/滤波逻辑')
chk('SpdActL' not in slh and 'SpdFilt' not in slh and
    'SpeedLoop_FilterTick' not in slh,
    'SpeedLoop.h 只保留PID/给定接口，不再声明测速状态')
chk('SpeedObserver.h' in main and 'SpeedObserver.h' in sl,
    'main 和 SpeedLoop.c 都包含 SpeedObserver.h')
chk('SpeedObserver_UpdateEMF' in main and 'SpeedObserver_Anchor' in main and
    'SpeedObserver_Init' in main,
    '主循环调用观测器的Init/Anchor/UpdateEMF')
chk('CurrentLoop.h' not in so and 'SpeedObserver' not in motor,
    'SpeedObserver 不依赖CurrentLoop，Motor 不再含测速函数')

# ---------- 02D 高频注入 R 迁移 ----------
chk('RId_SetEnable(0);' in main, 'Menu_Enter 先撤掉注入')
chk(re.search(r'if \(State == MENU_SPD_CTRL \|\| State == MENU_BAL\)\s*\n\s*\{\s*\n\s*RId_SetEnable\(1\);', main) is not None,
    '速度界面和直立界面都打开 R 注入')
chk('RId_BackgroundTask(&Ra_mOhm_L_estimate, &Ra_mOhm_R_estimate);' in main and
    'if (RIdDiv >= 2)' in main and 'RIdDiv = 0;' in main,
    'TIM1 2ms任务调用 RId_BackgroundTask(&Ra_L, &Ra_R)')
chk('int Ra_mOhm_L_estimate = EMF_RA_MOHM_L;' in main and
    'int Ra_mOhm_R_estimate = EMF_RA_MOHM_R;' in main,
    'main 定义并持有 Ra_mOhm_L/R_estimate')
chk('GetSpeed_FromEMF(1, CurInst_L)' not in main and
    'GetSpeed_FromEMF(2, CurInst_R)' not in main,
    '1ms 中断不再用瞬时电流算 EMF')
chk('RId_SetEnable(0);' in cl,
    '电流环关闭时撤注入')
chk('InvFilter_CurrentSample(' in cl and 'Add_HFItoCCR(' in cl,
    '20kHz中断调用采样和HFI叠加函数')
chk('RId_Sample' not in (re_c + re_h + cl + main),
    '旧 RId_Sample 名称已全部替换为 InvFilter_CurrentSample')
chk(all(name in re_c for name in ('RId_ProcessChannel', 'RId_ProcessBlock',
                                  'RId_BackgroundTask', 'RId_SetEnable',
                                  'InvFilter_CurrentSample', 'Add_HFItoCCR')),
    '5个原有函数 + Add_HFItoCCR 都在 ResistanceEstimator.c')
chk('RIdPhase' in re_h and 'RIdEn' in re_h and 'Add_HFItoCCR' in re_h,
    'ResistanceEstimator.h 暴露相位/使能与HFI接口')
chk('ResistanceEstimator.h' in main and 'ResistanceEstimator.h' in cl,
    'main 和 CurrentLoop 都包含 ResistanceEstimator.h')
chk('RId_SetEnable' not in clh, 'CurrentLoop.h 不再声明 R 估计接口')
chk('ResistanceEstimator.c' in read('Project.uvprojx'),
    'ResistanceEstimator.c 已加入 Keil 工程')
chk('void RId_BackgroundTask(int *Ra_mOhm_L, int *Ra_mOhm_R)' in re_c and
    'void RId_BackgroundTask(int *Ra_mOhm_L, int *Ra_mOhm_R)' in re_h,
    'RId_BackgroundTask 改为 int *Ra_mOhm_L/R 参数')
chk('*Ra_mOhm_L = (int)RIdL_mOhm;' in re_c and
    '*Ra_mOhm_R = (int)RIdR_mOhm;' in re_c,
    'RId_BackgroundTask 通过指针写出左右R')
chk('RIdMeanUL_mV' in re_c and 'RIdMeanUR_mV' in re_c and
    'RIdMeanIL_mA' in re_c and 'RIdMeanIR_mA' in re_c,
    'R模块保存最近2ms窗平均U/I')
chk('GetSpeed_FromEMF_Avg' not in re_c,
    'R模块不再自己消费R算EMF，改为由主循环传R')
chk('SpeedObserver_UpdateEMF(RIdMeanUL_mV, RIdMeanIL_mA,' in main and
    'Ra_mOhm_L_estimate,' in main and
    'RIdMeanUR_mV, RIdMeanIR_mA,' in main and
    'Ra_mOhm_R_estimate);' in main,
    '主循环把在线Ra与2ms平均U/I传给观测器')
chk('if (RaMohm <= 0)' in so,
    'R无效时退回冷态R')
chk('SpeedObserver_CalcEMF' in so and 'SpeedObserver_UpdateEMF' in soh,
    'SpeedObserver 提供在线R的EMF测速接口')
chk('Ra_mOhm_L_estimate' in main and 'Ra_mOhm_R_estimate' in main and
    'R mOhm:L%4d R%4d' in main,
    '速度界面显示主循环持有的在线R估计')

print('=== %d PASS / %d FAIL ===' % (ok, bad))
sys.exit(1 if bad else 0)
