# -*- coding: utf-8 -*-
"""02F 反电动势 PLL 测高速工程校验。

检查：
  * 无感测速已封装到 SpeedEstimator.c/.h（HF+EMF、EMF+PLL、粗估、两段式）；
  * 高频方波注入封装到 MyHFI.c/.h，采样/在线 R 封装到 ResistanceEstimator.c/.h；
  * 速度环反馈为编码器；
  * 无感测速两段式：<200rpm 用 HF+EMF，>200rpm 用 EMF+PLL，两轮独立切换；
  * PLL 不写 SpdAct、CurRef，速度环不受影响；
  * PLL 的 EMF 用宏定义电阻 R 计算，20kHz 采样、5kHz 混频；
  * PLL 的 6 次谐波粗估只用 2ms 平均 EMF + 宏定义 R（不依赖 HFI 在线 R），
    并由粗估频率设置 EMF 高通 0.8×、低通 1.5×；
  * PLL 模块参数与环路模型能在 200rpm 以上（换向 185.5~1113Hz）捕获；
  * 快速升速（1000/5000/8000Hz/s）不丢锁，锁到 0.5×/2.0× 错误谐波时
    粗估频率一致性保护能重新播种到 6 次谐波；
  * 构建 0 Error / 0 Warning，关键符号在 map 中。
"""

import math
import os
import re
import sys

sys.stdout.reconfigure(encoding="utf-8")
ROOT = os.path.dirname(os.path.abspath(__file__))

ok = bad = 0


def chk(cond, msg):
    global ok, bad
    if cond:
        ok += 1
        print("PASS", msg)
    else:
        bad += 1
        print("FAIL", msg)


def read(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8", errors="replace") as f:
        return f.read()


def strip_c_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//.*", "", text)
    return text


def macro(text, name):
    m = re.search(r"#define\s+%s\s+([0-9.]+)f?" % re.escape(name), text)
    if not m:
        raise RuntimeError("macro not found: " + name)
    return float(m.group(1))


main = read("User/main.c")
cl = read("Hardware/CurrentLoop.c")
sl = read("Hardware/SpeedLoop.c")
serial = read("Hardware/Serial.c")
serial_h = read("Hardware/Serial.h")
pll_h = read("Hardware/SpeedEstimator.h")
pll_c = read("Hardware/SpeedEstimator.c")
res_h = read("Hardware/ResistanceEstimator.h")
res_c = read("Hardware/ResistanceEstimator.c")
myhfi_h = read("Hardware/MyHFI.h")
myhfi_c = read("Hardware/MyHFI.c")
motor_c = read("Hardware/Motor.c")
motor_h = read("Hardware/Motor.h")
project = read("Project.uvprojx")
log = read("_build_cli.log")
image_map = read("Listings/Project.map")

# ---------- 编译与镜像 ----------
m = re.search(r"(\d+) Error\(s\), (\d+) Warning\(s\)", log)
chk(m is not None and m.group(1) == "0" and m.group(2) == "0",
    "02F 编译：%s Error / %s Warning"
    % (m.group(1) if m else "?", m.group(2) if m else "?"))
for sym in ("SpeedEstimator_Init", "SpeedEstimator_SampleEmf",
            "SpeedEstimator_UpdateEmfWindow", "SpeedEstimator_PllUpdate",
            "SpeedEstimator_Update10ms", "SpeedEstimator_Tick1ms",
            "ResistanceEstimator_Sample", "ResistanceEstimator_BackgroundTask",
            "MyHFI_Init", "MyHFI_SetEnable", "MyHFI_AddToDuty", "SpeedLoop_Update"):
    chk(sym in image_map, "%s 在最终 map 中" % sym)

for f in ("SpeedEstimator.c", "SpeedEstimator.h",
          "ResistanceEstimator.c", "ResistanceEstimator.h",
          "MyHFI.c", "MyHFI.h"):
    chk(f in project, "Keil 工程包含 %s" % f)

# ---------- 速度环反馈改为编码器 ----------
chk("SpdActL = EncSpdL;" in sl and "SpdActR = EncSpdR;" in sl,
    "速度环反馈 SpdAct 改为编码器 EncSpd")
chk("HfEmfSpdL = (int16_t)HfL;" in pll_c and "HfEmfSpdR = (int16_t)HfR;" in pll_c,
    "HF+EMF 平滑结果转成 HfEmfSpd 的代码已迁到 SpeedEstimator")
sl_code = strip_c_comments(sl)
chk("PllSpd" not in sl_code and "HfEmfSpd" not in sl_code and
    "SpdFilt" not in sl_code,
    "SpeedLoop.c 已不含无感测速，只保留编码器速度环")
chk(re.search(r"else if \(State == MENU_SPD_CTRL\)\s*\{\s*ResistanceEstimator_SetEnable\(1\);",
              main, re.S) is not None,
    "进入速度界面仍打开 500Hz 注入/R 在线修正")
chk(re.search(r"if \(State == MENU_R_TEST\)\s*\{\s*CurrentLoop_Reset\(\);\s*"
              r"HfiEnL = 1;[^\n]*\n\s*HfiEnR = 1;\s*"
              r"ResistanceEstimator_SetEnable\(1\);",
              main, re.S) is not None,
    "R Test 进入时强制打开两轮 HFI（避免速度页退出后 HfiEn=0 导致不注入）")
chk("ResistanceEstimator_BackgroundTask()" in main,
    "1ms 中断仍调用 ResistanceEstimator 后台")

# ---------- 两段式无感测速 ----------
chk(re.search(r"#define\s+SEN_SWITCH_RPM\s+200\b", pll_h) is not None,
    "无感切换阈值 SEN_SWITCH_RPM = 200rpm（当前整定）")
chk(re.search(r"#define\s+SEN_SWITCH_CONFIRM_TICKS\s+5\b", pll_h) is not None,
    "切换确认 5 拍（10ms 速度环节拍下约 50ms）")
chk(re.search(r"#define\s+SEN_SWITCH_USE_ENCODER\s+1\b", pll_h) is not None,
    "切换默认用编码器转速判断（可用宏改为纯无感）")
chk("SpeedEstimator_SenUpdateOne(EncL, HfEmfSpdL, PllSpdL," in pll_c and
    "SpeedEstimator_SenUpdateOne(EncR, HfEmfSpdR, PllSpdR," in pll_c,
    "SpeedEstimator 内左右轮各自切换，模式独立")
chk("*Out = (*Mode) ? PllSpd : HfSpd;" in pll_c,
    "选中速度按模式在 HF+EMF 和 EMF+PLL 间切换")
chk("SenSpdL = 0;" in pll_c and "SenModeL = 0;" in pll_c and
    "SpeedEstimator_Reset();" in main,
    "进入/退出速度界面通过 SpeedEstimator_Reset() 清两段式状态")
chk("HfiEnL = (SenModeL == 0) ? 1 : 0;" in pll_c and
    "HfiEnR = (SenModeR == 0) ? 1 : 0;" in pll_c,
    "PLL 模式对应轮关闭 HFI，HF+EMF 轮保留 HFI")
chk("if (HfiEnL)	{*DutyL += Inj;}" in myhfi_c and
    "if (HfiEnR)	{*DutyR += Inj;}" in myhfi_c and
    "MyHFI_AddToDuty(HfiEnL, HfiEnR, &DutyL, &DutyR);" in cl,
    "MyHFI 注入按左右轮 HfiEn 独立使能，CurrentLoop 调用注入接口")

# ---------- PLL 仅为观测 ----------
chk("SpeedEstimator_SampleEmf(ActL, ActR, CurDutyL, CurDutyR);" in cl,
    "CurrentLoop 的 20kHz 中断调用 SpeedEstimator 瞬时 EMF/PLL 采样")
chk("SpeedEstimator_PllUpdate();" in main,
    "TIM1 的 2ms 任务调用 SpeedEstimator 更新 PLL 环路")
chk("if (i == 0)	{PllSpdL = (int16_t)p;}" in pll_c and
    "else		{PllSpdR = (int16_t)p;}" in pll_c,
    "PLL 输出写入 PllSpdL/R")
chk("PllSpd" not in cl and "PllSpd" not in sl,
    "PLL 输出不写 SpdAct/CurRef，速度环不受影响")
chk("MenuState == MENU_SPD_CTRL" in main and
    "EP_SEED_MIN_RPM" in pll_h and
    "SpeedEstimator_PllSeedRpm(&SpeedEst[i], cr)" in pll_c and
    "if (SpeedEst[i].coarse_rpm < 0.0f)	{p = -p;}" in pll_c,
    "PLL 未播种时用宏定义 R 的反电动势粗估播种/判方向（不依赖 HfEmfSpd）")
main_code = strip_c_comments(main)
chk("EmfPll" not in main_code and "EmfPll" not in strip_c_comments(cl) and
    "EmfPll" not in sl_code and "EmfPll" not in strip_c_comments(motor_c),
    "EmfPll 旧代码不再出现在 main/CurrentLoop/SpeedLoop/Motor")

# ---------- EMF 计算使用宏定义 R ----------
chk("EMF_RA_MOHM_L" in pll_c and "EMF_RA_MOHM_R" in pll_c and
    "EMF_PLL_L_COMP" in pll_h,
    "SpeedEstimator 的 EMF 使用 EMF_RA_MOHM_L/R 宏，并标出 L 补偿开关")
chk("EMF_L_UH_L" in pll_c and "EMF_L_UH_R" in pll_c,
    "PLL 用 L 宏补 L·di/dt，抵消 500Hz 注入残差")
chk("EMF_RC_A_Q8" in pll_h and "EMF_RC_INV_Q8" in pll_h and
    "EMF_RC_A_Q8" in pll_c and "EMF_RC_INV_Q8" in pll_c,
    "对 100us RC 电流做 20kHz 逆滤波，R/L 压降才对齐")
chk(("速度环仍用编码器" in pll_h or "只用于无感测速" in pll_h),
    "SpeedEstimator.h 明确无感测速不进入速度环")
chk("EP_EMF_HPF_RATIO" in pll_h and "0.8f" in pll_h,
    "EMF 高通截止使用 0.8 × 6 次谐波频率")
chk("EP_EMF_LPF_RATIO" in pll_h and "1.5f" in pll_h,
    "新增 EMF 低通截止使用 1.5 × 粗估 6 次谐波频率")
chk("est->hp_alpha = SpeedEstimator_CalcAlphaQ15(EP_EMF_HPF_RATIO * coarse_freq_hz);" in pll_c and
    "est->lp_alpha = SpeedEstimator_CalcAlphaQ15(EP_EMF_LPF_RATIO * coarse_freq_hz);" in pll_c,
    "高通/低通截止由粗估 6 次谐波频率同时设置")
chk("est->lp += (((eac - est->lp) * est->lp_alpha) + 16384) >> 15;" in pll_c,
    "EMF 采样链在高通之后、混频之前加入 Q15 低通")
chk("SpeedEstimator_SetFilterCutoffs(est, f);" in pll_c and
    "SpeedEstimator_SetFilterCutoffs(est, EP_EMF_HPF_HZ);" in pll_c,
    "播种/失锁回退也同步设置高通和低通截止")
chk("EP_EMF_HPF_RATIO * est->f_est" not in pll_c,
    "高通截止不再跟随 PLL 自身 f_est")

# ---------- PLL 粗估：2ms 平均 EMF + 宏定义 R ----------
chk("SpeedEstimator_CalcRpm(1, UmVL, ImAL, RmL)" in pll_c and
    "SpeedEstimator_CalcRpm(1, UmVL, ImAL, 0)" in pll_c and
    "SpeedEstimator_CalcRpm(2, UmVR, ImAR, RmR)" in pll_c and
    "SpeedEstimator_CalcRpm(2, UmVR, ImAR, 0)" in pll_c,
    "SpeedEstimator 同一入口既算在线 R 的 HF+EMF，也传 R=0 算宏 R 粗估")
chk("SpeedEstimator_SetCoarseRpm(&SpeedEst[0], (float)coarseL);" in pll_c and
    "SpeedEstimator_SetCoarseRpm(&SpeedEst[1], (float)coarseR);" in pll_c,
    "两轮宏 R 粗估分别更新 PLL 滤波器")
chk("SpeedEstimator_UpdateEmfWindow(RIdMeanUL_mV, RIdMeanIL_mA, RIdL_mOhm," in main and
    "RIdMeanUR_mV, RIdMeanIR_mA, RIdR_mOhm);" in main,
    "main 在 ResistanceEstimator 处理完新窗后用平均 U/I 和在线 R 驱动无感测速")
chk("GetSpeed_FromEMF" not in motor_c and "GetSpeed_FromEMF" not in motor_h,
    "反电动势转速函数已从 Motor 移走，Motor 只保留电机驱动/参数宏")

# ---------- ResistanceEstimator 模块 ----------
chk("ResistanceEstimator_Sample(" in cl and
    "ResistanceEstimator_BackgroundTask()" in main and
    "MyHFI_AddToDuty(" in cl and
    "ResistanceEstimator_SetEnable(" in main,
    "CurrentLoop/main 只通过 ResistanceEstimator/MyHFI API 使用 HFI/RId")
chk("RId_ProcessChannel" not in cl and "RId_ProcessBlock" not in cl and
    "RId_Sample" not in cl and "RId_BackgroundTask" not in cl,
    "RId 的采样/后台/最小二乘代码已从 CurrentLoop 移出")
chk("ResistanceEstimator_ProcessChannel" in res_c and
    "ResistanceEstimator_ProcessBlock" in res_c and
    "RIdL_mOhm" in res_c and "RIdMeanUL_mV" in res_c,
    "ResistanceEstimator 实现 RL 最小二乘、在线 R 和 2ms 平均 U/I")
chk("MyHFI_SetEnable" in res_c and "MyHFI_Init" in res_c,
    "ResistanceEstimator 使能/初始化时同步 MyHFI 注入状态")
chk("HFI_INJ_CCR" in myhfi_h and "MyHFI_AddToDuty" in myhfi_h and
    "HFI_PERIOD_N" in myhfi_h,
    "MyHFI.h 暴露注入幅度、500Hz周期和按轮注入接口")
chk("HfiEnL" in myhfi_c and "HfiEnR" in myhfi_c,
    "MyHFI 注入按左右轮独立开关")

# ---------- PLL 参数 ----------
sample_hz = macro(pll_h, "EP_SAMPLE_HZ")
loop_ts = macro(pll_h, "EP_LOOP_TS_S")
fn = macro(pll_h, "EP_LOOP_FN_HZ")
zeta = macro(pll_h, "EP_LOOP_ZETA")
pd_lp = macro(pll_h, "EP_PD_LP_HZ")
events = macro(pll_h, "EP_EVENTS_PER_REV")
gear = macro(pll_h, "EP_GEAR_RATIO")
fmin = macro(pll_h, "EP_FREQ_MIN_HZ")
fmax = macro(pll_h, "EP_FREQ_MAX_HZ")
lock_amp = macro(pll_h, "EP_LOCK_AMP_MV")
hpf_ratio = macro(pll_h, "EP_EMF_HPF_RATIO")
lpf_ratio = macro(pll_h, "EP_EMF_LPF_RATIO")
guard_lo = macro(pll_h, "EP_COARSE_GUARD_LO")
guard_hi = macro(pll_h, "EP_COARSE_GUARD_HI")
guard_ticks = int(macro(pll_h, "EP_COARSE_GUARD_TICKS"))
chk(abs(sample_hz - 5000.0) < 1e-6, "PLL 采样率 5kHz（20kHz/4）")
chk(abs(loop_ts - 0.002) < 1e-9, "PLL 环路周期 2ms")
chk(fmin <= 185.5 < fmax and fmax > 1113.0,
    "频率范围覆盖 200rpm 以上 6 次谐波 185.5~1113Hz")
chk(abs(hpf_ratio - 0.8) < 1e-6, "高通比例宏为 0.8")
chk(abs(lpf_ratio - 1.5) < 1e-6, "低通比例宏为 1.5")
chk(guard_lo < 1.0 < guard_hi and guard_ticks >= 2,
    "PLL 粗估频率一致性保护参数有效（%.2f ~ %.2f，%d 拍确认）"
    % (guard_lo, guard_hi, guard_ticks))
chk("est->bad_freq_count" in pll_c and
    "SpeedEstimator_PllSeedRpm(est, est->coarse_rpm)" in pll_c,
    "SpeedEstimator 固件在 PLL 连续偏离粗估频率后重新播种")

# ---------- 显示 / 串口 ----------
for s in ("PLLrpm", "SenRPM", "HfEmfSpd"):
    chk(s in main, "速度界面显示：%s" % s)
chk("Mode   :L %c R %c" in main,
    "速度界面显示左右轮 H/P 模式")
chk("Serial_SendScope(EncSpdL, HfEmfSpdL, PllSpdL, SenSpdL," in main and
    "EncSpdR, HfEmfSpdR, PllSpdR, SenSpdR)" in main,
    "蓝牙串口示波帧包含编码器/EMF+HF/PLL/两段式无感四列")
chk("Serial_PutFixed4(p, PllL)" in serial and
    "Serial_PutFixed4(p, PllR)" in serial,
    "Serial.c 实际发送 PLL 左右列")
chk("Serial_PutFixed4(p, EncL)" in serial and
    "Serial_PutFixed4(p, HfL)" in serial and
    "Serial_PutFixed4(p, SenL)" in serial and
    "Serial_PutFixed4(p, SenR)" in serial,
    "串口帧实际发送编码器/EMF+HF/两段式无感列")
chk(re.search(r"#define\s+SER_PERIOD_MS\s+60\b", main) is not None,
    "八列示波帧发送节拍改为 60ms")

# ---------- 数值模型：PLL 捕获 ----------
def simulate(f_true, coarse_pct, duration=2.0, amp=100.0, dc=1000.0,
             harm3=0.4, tone_amp=0.0):
    """复现环路行为（浮点形式）：宏 R 粗估频率设置 EMF HPF/LPF + 5kHz 采样，
       验证 6 次谐波捕获。粗估误差由 coarse_pct 模拟，PLL 种子也用该粗估频率。
       PLL 高速段 HFI 已关，不再加入 500Hz 注入测试分量。"""
    fs = sample_hz
    ts = 1.0 / fs
    f_coarse = f_true * (1.0 + coarse_pct / 100.0)
    f_seed = f_coarse
    hp_alpha = 1.0 - math.exp(-2.0 * math.pi * hpf_ratio * f_coarse / fs)
    lp_alpha = 1.0 - math.exp(-2.0 * math.pi * lpf_ratio * f_coarse / fs)
    pd_alpha = 1.0 - math.exp(-2.0 * math.pi * pd_lp / fs)
    wn = 2.0 * math.pi * fn
    kp = zeta * wn / math.pi
    ki = wn * wn / (2.0 * math.pi)

    phase = 0.0
    f_int = f_seed
    f_est = f_seed
    f_word = f_seed
    dc_est = 0.0
    lp_state = 0.0
    i1 = i2 = q1 = q2 = 0.0
    valid = False
    low_count = 0
    f_sum = 0.0
    f_cnt = 0
    n = int(duration * fs)
    for k in range(n):
        t = k * ts
        e = (dc
             + amp * math.cos(2.0 * math.pi * f_true * t + 0.5)
             + harm3 * amp * math.cos(6.0 * math.pi * f_true * t + 0.3)
             + tone_amp * math.cos(2.0 * math.pi * 500.0 * t + 0.7))
        dc_est += (e - dc_est) * hp_alpha
        eac = e - dc_est
        lp_state += (eac - lp_state) * lp_alpha
        eac = lp_state
        s = math.sin(phase)
        c = math.cos(phase)
        mi = eac * c
        mq = -eac * s
        i1 += (mi - i1) * pd_alpha
        i2 += (i1 - i2) * pd_alpha
        q1 += (mq - q1) * pd_alpha
        q2 += (q1 - q2) * pd_alpha
        phase = (phase + 2.0 * math.pi * f_word * ts) % (2.0 * math.pi)
        if (k + 1) % 10 == 0:
            err = math.atan2(q2, i2)
            f_cmd = min(max(f_int + kp * err, fmin), fmax)
            f_est = f_cmd
            amp2 = i2 * i2 + q2 * q2
            if amp2 > lock_amp * lock_amp:
                valid = True
                low_count = 0
            else:
                valid = False
                low_count += 1
                if low_count >= 250:
                    return False, f_est
            f_int = min(max(f_int + ki * err * loop_ts, fmin), fmax)
            f_word = min(max(f_int + kp * err, fmin), fmax)
            if k >= n - int(0.5 * fs):
                f_sum += f_est
                f_cnt += 1
    f_avg = f_sum / f_cnt if f_cnt else f_est
    return abs(f_avg - f_true) / f_true < 0.01 and valid, f_avg


for f_true in (185.5, 300.0, 750.0, 1113.0):
    for coarse_pct in (-5.0, 0.0, 5.0):
        ok_lock, f_end = simulate(f_true, coarse_pct)
        chk(ok_lock,
            "换向 %.1fHz、宏R粗估误差 %+.0f%%：PLL 末段平均 %.2fHz"
            % (f_true, coarse_pct, f_end))


# ---------- 数值模型：快速加减速与错误谐波恢复 ----------
def simulate_ramp(rate, coarse_pct=0.0, seed_mult=1.0, duration=2.5,
                  f_start=185.5, f_end=1113.0, amp=100.0, dc=1000.0):
    """真实频率按 rate(Hz/s) 从 f_start 线性升到 f_end 后保持。
       复现 SpeedEstimator 的粗估频率一致性保护和错误频率播种恢复：
       若 PLL 频率连续 guard_ticks 个 2ms 拍偏离粗估窗口，就用粗估频率
       重新播种（清相位/IQ）。返回 (末段是否锁定, 末段平均, 当前真值)。"""
    fs = sample_hz
    ts = 1.0 / fs
    wn = 2.0 * math.pi * fn
    kp = zeta * wn / math.pi
    ki = wn * wn / (2.0 * math.pi)
    pd_alpha = 1.0 - math.exp(-2.0 * math.pi * pd_lp / fs)

    f_coarse = f_start * (1.0 + coarse_pct / 100.0)
    f_int = f_coarse * seed_mult
    f_word = f_int
    f_est = f_int
    f_out = f_int
    phase = 0.0
    true_phase = 0.0
    dc_est = 0.0
    lp_state = 0.0
    i1 = i2 = q1 = q2 = 0.0
    hp_alpha = 1.0 - math.exp(-2.0 * math.pi * hpf_ratio * f_coarse / fs)
    lp_alpha = 1.0 - math.exp(-2.0 * math.pi * lpf_ratio * f_coarse / fs)
    low_count = 0
    valid = False
    bad_freq_count = 0
    f_sum = 0.0
    f_cnt = 0
    n = int(duration * fs)
    f_true = f_start

    for k in range(n):
        t = k * ts
        f_true = min(f_start + rate * t, f_end)
        if k > 0:
            true_phase += 2.0 * math.pi * f_true * ts
        e = (dc
             + amp * math.cos(true_phase + 0.5)
             + 0.4 * amp * math.cos(2.0 * true_phase + 1.0)
             + 0.4 * amp * math.cos(3.0 * true_phase + 1.5))
        dc_est += (e - dc_est) * hp_alpha
        eac = e - dc_est
        lp_state += (eac - lp_state) * lp_alpha
        eac = lp_state
        s = math.sin(phase)
        c = math.cos(phase)
        mi = eac * c
        mq = -eac * s
        i1 += (mi - i1) * pd_alpha
        i2 += (i1 - i2) * pd_alpha
        q1 += (mq - q1) * pd_alpha
        q2 += (q1 - q2) * pd_alpha
        phase = (phase + 2.0 * math.pi * f_word * ts) % (2.0 * math.pi)

        if (k + 1) % 10 == 0:
            f_coarse = (1.0 + coarse_pct / 100.0) * f_true
            hp_alpha = 1.0 - math.exp(-2.0 * math.pi * hpf_ratio * f_coarse / fs)
            lp_alpha = 1.0 - math.exp(-2.0 * math.pi * lpf_ratio * f_coarse / fs)
            err = math.atan2(q2, i2)
            f_cmd = min(max(f_int + kp * err, fmin), fmax)
            f_est = f_cmd

            if f_coarse > 0.0 and (f_est < guard_lo * f_coarse or
                                   f_est > guard_hi * f_coarse):
                bad_freq_count += 1
                if bad_freq_count >= guard_ticks:
                    # 与固件一致：用粗估频率重新播种，清相位/IQ
                    f_int = f_coarse
                    f_word = f_coarse
                    f_est = f_coarse
                    f_out = f_coarse
                    phase = 0.0
                    i1 = i2 = q1 = q2 = 0.0
                    low_count = 0
                    valid = False
                    bad_freq_count = 0
                    continue
            else:
                bad_freq_count = 0

            amp2 = i2 * i2 + q2 * q2
            if amp2 > lock_amp * lock_amp:
                valid = True
                low_count = 0
                f_out = f_cmd
            else:
                valid = False
                low_count += 1
                if low_count >= 250:
                    return False, f_est, f_true

            f_int = min(max(f_int + ki * err * loop_ts, fmin), fmax)
            f_word = min(max(f_int + kp * err, fmin), fmax)
            if k >= n - int(0.5 * fs):
                f_sum += f_out
                f_cnt += 1

    f_avg = f_sum / f_cnt if f_cnt else f_out
    return abs(f_avg - f_true) / f_true < 0.02 and valid, f_avg, f_true


for rate in (1000.0, 5000.0, 8000.0):
    for coarse_pct in (-5.0, 0.0, 5.0):
        ok_ramp, f_avg, f_final = simulate_ramp(rate, coarse_pct)
        chk(ok_ramp,
            "升速 %.0fHz/s、宏R粗估误差 %+.0f%%：末段平均 %.2fHz（真值 %.2fHz）"
            % (rate, coarse_pct, f_avg, f_final))

for seed_mult in (0.5, 2.0):
    ok_ramp, f_avg, f_final = simulate_ramp(5000.0, 0.0, seed_mult=seed_mult)
    chk(ok_ramp,
        "PLL 初始锁到错误谐波(%.1f×)、升速 5000Hz/s：恢复到 %.2fHz（真值 %.2fHz）"
        % (seed_mult, f_avg, f_final))

print("=== %d PASS / %d FAIL ===" % (ok, bad))
sys.exit(1 if bad else 0)
