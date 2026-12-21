# -*- coding: utf-8 -*-
"""02E 高频注入测电阻 + PLL 低速观测工程校验。

检查：
  * 新模块是否进入 Keil 工程和最终镜像；
  * PLL 输出是否只用于显示/串口，SpeedLoop 中没有引用 PLL 去写 SpdAct/CurRef；
  * R 原始值与过滤链、PLL 正交鉴相、自动粗捕获代码是否存在；
  * 用 Python 复现 ResistanceEstimator + SpeedEstimator 的定点逻辑，
    在 30rpm / 100rpm 下验证 PLL 能锁定并换算到输出轴 rpm；
    并验证短时丢样/幅值不足时输出保持，持续 500ms 无效才归零。

运行：
    python _verify_02e.py
"""

import math
import os
import re
import sys

sys.stdout.reconfigure(encoding="utf-8")
ROOT = os.path.dirname(os.path.abspath(__file__))

ok = 0
bad = 0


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


def macro(header, name):
    m = re.search(r"#define\s+%s\s+([0-9.]+)f?" % re.escape(name), header)
    if not m:
        raise RuntimeError("macro not found: " + name)
    return float(m.group(1))


main = read(os.path.join("User", "main.c"))
current = read(os.path.join("Hardware", "CurrentLoop.c"))
current_h = read(os.path.join("Hardware", "CurrentLoop.h"))
speed_loop = read(os.path.join("Hardware", "SpeedLoop.c"))
serial = read(os.path.join("Hardware", "Serial.c"))
serial_h = read(os.path.join("Hardware", "Serial.h"))
re_h = read(os.path.join("Hardware", "ResistanceEstimator.h"))
se_h = read(os.path.join("Hardware", "SpeedEstimator.h"))
se_c = read(os.path.join("Hardware", "SpeedEstimator.c"))
project = read("Project.uvprojx")
log = read("_build_cli.log")
image_map = read(os.path.join("Listings", "Project.map"))

# ---------- 编译与镜像 ----------
m = re.search(r"(\d+) Error\(s\), (\d+) Warning\(s\)", log)
chk(m is not None and m.group(1) == "0" and m.group(2) == "0",
    "02E 编译：%s Error / %s Warning"
    % (m.group(1) if m else "?", m.group(2) if m else "?"))

for sym in ("ResistanceEstimator_Update", "SpeedEstimator_Update",
            "SpeedEstimator_Skip", "SpeedEstimator_SeedRpm",
            "SpeedEstimator_IsSeeded", "SpeedEstimator_GetOutputRpm",
            "RId_BackgroundTask"):
    chk(sym in image_map, "%s 在最终 map 中" % sym)

for f in ("ResistanceEstimator.c", "ResistanceEstimator.h",
          "SpeedEstimator.c", "SpeedEstimator.h"):
    chk(f in project, "Keil 工程包含 %s" % f)

# ---------- 模块职责和数据通路 ----------
chk("RIdRawL_mOhm" in current_h and "RIdRawR_mOhm" in current_h,
    "CurrentLoop 暴露未经16ms平滑的原始R")
chk("RIdRawL_mOhm = (int16_t)Rm" in current and
    "RIdRawR_mOhm = (int16_t)Rm" in current,
    "原始R在16ms平滑前保存")
chk("uint8_t RId_BackgroundTask(void)" in current_h and
    "return 1;" in current,
    "RId_BackgroundTask 返回新2ms块标志")
chk("ResistanceEstimator_Update" in main and
    "SpeedEstimator_Update" in main,
    "主ISR把R_ac送给SpeedEstimator")
chk("PllObs_UpdateChannel" in main and
    "PllSpdL" in main and "PllSpdR" in main,
    "PLL输出经PllSpdL/R送出")
chk("SpeedEstimator_Skip(pll)" in main and
    "f = SpeedEstimator_GetOutputRpm(pll)" in main,
    "原始R无效时调用Skip并保持输出，而不是把PllSpd清0")
chk("PLL_EMF_SEED_ENABLE" in main and
    "SpeedEstimator_SeedRpm(pll, (float)sr)" in main and
    "SpdActL" in main and "SpdActR" in main,
    "未播种时用EMF+HF转速给PLL播种（可宏关闭）")

# PLL不得进入速度环：去掉注释后，SpeedLoop.c 中不应出现 PLL/Estimator
sl_code = strip_c_comments(speed_loop)
chk("Pll" not in sl_code and "SpeedEstimator" not in sl_code and
    "ResistanceEstimator" not in sl_code,
    "SpeedLoop.c 未引用PLL/Estimator，PLL不进入速度环")
chk("ActL = (SpdFiltL + 8) >> 4;" in sl_code and
    "ActR = (SpdFiltR + 8) >> 4;" in sl_code,
    "速度反馈仍只取EMF平滑值")

# ---------- 正交相干鉴相实现 ----------
chk("sinf(est->theta)" in se_c and "cosf(est->theta)" in se_c,
    "PLL使用NCO正弦/余弦做正交下变频")
chk("atan2f(est->z2_im, est->z2_re)" in se_c,
    "鉴相输出用两级低通后的atan2")
chk("est->z1_re" in se_c and "est->z2_re" in se_c,
    "I/Q两路均经两级低通")
chk("SE_SEED_PERIOD_MIN" in se_h and "SE_SEED_MIN_PEAK_OHM" in se_h,
    "包含过零周期粗捕获")
chk("SE_PD_LP_HZ" in se_h and "SE_LOOP_FN_HZ" in se_h,
    "鉴相低通/环路自然频率可配置")

# ---------- 串口帧 ----------
chk("PllL" in serial_h and "PllR" in serial_h,
    "串口示波帧接口包含左/右PLL列")
chk("Serial_PutFixed4(p, EmfL)" in serial and
    "Serial_PutFixed4(p, PllL)" in serial and
    "Serial_PutFixed4(p, PllR)" in serial,
    "串口帧实际发出EMF/误差/PLL六列")

# ---------- 数值模型：过滤器 + PLL ----------
re_ts = macro(re_h, "RE_SAMPLE_TS_S")
re_hpf = macro(re_h, "RE_HPF_HZ")
re_lpf = macro(re_h, "RE_LPF_HZ")
se_ts = macro(se_h, "SE_TS_S")
pd_lp = macro(se_h, "SE_PD_LP_HZ")
loop_fn = macro(se_h, "SE_LOOP_FN_HZ")
loop_zeta = macro(se_h, "SE_LOOP_ZETA")
events = macro(se_h, "SE_EVENTS_PER_REV")
gear = macro(se_h, "SE_GEAR_RATIO")
seed_hyst = macro(se_h, "SE_SEED_HYST_OHM")
seed_peak = macro(se_h, "SE_SEED_MIN_PEAK_OHM")
seed_pmin = macro(se_h, "SE_SEED_PERIOD_MIN")
seed_pmax = macro(se_h, "SE_SEED_PERIOD_MAX")
seed_tol = macro(se_h, "SE_SEED_PERIOD_TOL")
peak_tau = macro(se_h, "SE_PEAK_TAU_S")
lock_amp = macro(se_h, "SE_LOCK_AMP_OHM")
lost_timeout = int(macro(se_h, "SE_LOST_TIMEOUT_TICKS"))
fmin = macro(se_h, "SE_FREQ_MIN_HZ")
fmax = macro(se_h, "SE_FREQ_MAX_HZ")

chk(abs(se_ts - 0.002) < 1e-9 and abs(re_ts - 0.002) < 1e-9,
    "R滤波和PLL均按2ms（500Hz）更新")

hp_alpha = 1.0 - math.exp(-2.0 * math.pi * re_hpf * re_ts)
lp_alpha = 1.0 - math.exp(-2.0 * math.pi * re_lpf * re_ts)
pd_alpha = 1.0 - math.exp(-2.0 * math.pi * pd_lp * se_ts)
peak_alpha = 1.0 - math.exp(-se_ts / peak_tau)
wn = 2.0 * math.pi * loop_fn
kp = loop_zeta * wn / math.pi
ki = wn * wn / (2.0 * math.pi)

chk(abs(kp - 1.6) < 0.01 and abs(ki - 6.2832) < 0.01,
    "PLL系数与 f_n=1Hz、zeta=0.8 一致（Kp=1.6，Ki=6.28）")


def simulate(nout_rpm, r0=2.65, duration=3.0, amp=0.5,
             drop_every=0, drop_len=1, loss_after=None, dip_windows=(),
             emf_seed=False, harm3=0.0, phi3=0.0):
    """复现 C 模块的过滤/鉴相/捕获/丢样保持逻辑。

    drop_every>0 时每 drop_every 拍丢掉 drop_len 个原始 R（模拟 RId 某窗无效）；
    loss_after 之后一直无原始 R；dip_windows 内的 R 纹波幅度降到 1/10。
    emf_seed=True 时模拟 main.c 的 SpeedEstimator_SeedRpm 兜底：未播种时
    用真实转速（相当于EMF+HF）给NCO初值；harm3 为三次谐波与基波的幅度比。
    """
    fs = 1.0 / se_ts
    n = int(duration * fs)
    f_true = events * gear * nout_rpm / 60.0

    rdc = r0
    rac = 0.0
    peak = 0.0
    theta = 0.0
    f_int = 0.0
    z1r = z1i = z2r = z2i = 0.0
    prev = 0.0
    tick = 0
    miss_count = 0
    last_tick = 0
    last_frac = 0.0
    have_last = False
    armed = False
    periods = []
    seeded = False
    valid = False
    f_out = 0.0
    low_count = 0
    fs_est = []
    valid_hist = []
    out_hist = []
    seeded_at = None

    for k in range(n):
        t = k * se_ts
        raw_valid = True
        if drop_every and (k % drop_every) < drop_len:
            raw_valid = False
        if loss_after is not None and t >= loss_after:
            raw_valid = False

        a = amp
        for lo, hi in dip_windows:
            if lo <= t < hi:
                a = amp * 0.1

        if raw_valid:
            raw = r0 + a * (math.cos(2.0 * math.pi * f_true * t)
                            + harm3 * math.cos(6.0 * math.pi * f_true * t + phi3))

            # ResistanceEstimator
            rdc += hp_alpha * (raw - rdc)
            hp = raw - rdc
            rac += lp_alpha * (hp - rac)

            if emf_seed and not seeded:
                f_int = f_true
                f_out = f_true
                theta = 0.0
                z1r = z1i = z2r = z2i = 0.0
                low_count = 0
                miss_count = 0
                periods = []
                have_last = False
                armed = False
                valid = False
                seeded = True
                if seeded_at is None:
                    seeded_at = t

            # SpeedEstimator_Update
            tick += 1
            miss_count = 0
            aa = abs(rac)
            if aa > peak:
                peak = aa
            else:
                peak += peak_alpha * (aa - peak)

            if not seeded:
                if rac < -seed_hyst:
                    armed = True
                if armed and prev < 0.0 and rac >= 0.0:
                    denom = rac - prev
                    frac = (-prev / denom) if denom != 0.0 else 0.0
                    if have_last:
                        period = (tick - 1 - last_tick) + (frac - last_frac)
                        if seed_pmin <= period <= seed_pmax:
                            if periods and abs(period - periods[-1]) > seed_tol * periods[-1]:
                                periods = []
                            periods.append(period)
                            if len(periods) > 3:
                                periods = periods[-3:]
                            if len(periods) == 3 and peak > seed_peak:
                                avg = sum(periods) / 3.0
                                fseed = 1.0 / (avg * se_ts)
                                if fmin <= fseed <= fmax:
                                    f_int = fseed
                                    f_out = fseed
                                    theta = 0.0
                                    z1r = z1i = z2r = z2i = 0.0
                                    seeded = True
                                    seeded_at = t
                                    low_count = 0
                                    valid = False
                                    periods = []
                        else:
                            periods = []
                    have_last = True
                    last_tick = tick - 1
                    last_frac = frac
                    armed = False

            if not seeded:
                fs_est.append(0.0)
                valid_hist.append(False)
                out_hist.append(0.0)
                prev = rac
                continue

            s = math.sin(theta)
            c = math.cos(theta)
            zr = rac * c
            zi = -rac * s
            z1r += pd_alpha * (zr - z1r)
            z1i += pd_alpha * (zi - z1i)
            z2r += pd_alpha * (z1r - z2r)
            z2i += pd_alpha * (z1i - z2i)
            e = math.atan2(z2i, z2r)
            f_cmd = min(max(f_int + kp * e, fmin), fmax)
            fs_est.append(f_cmd)

            amp2 = z2r * z2r + z2i * z2i
            if amp2 > lock_amp * lock_amp:
                low_count = 0
                valid = True
                f_out = f_cmd
            else:
                valid = False
                low_count += 1
                if low_count >= lost_timeout:
                    seeded = False
                    theta = 0.0
                    f_int = 0.0
                    z1r = z1i = z2r = z2i = 0.0
                    peak = 0.0
                    prev = 0.0
                    tick = 0
                    miss_count = 0
                    last_tick = 0
                    last_frac = 0.0
                    have_last = False
                    armed = False
                    periods = []
                    low_count = 0
                    valid = False
                    f_out = 0.0
                    valid_hist.append(False)
                    out_hist.append(0.0)
                    continue

            f_int = min(max(f_int + ki * e * se_ts, fmin), fmax)
            f_nco = min(max(f_int + kp * e, fmin), fmax)
            theta += 2.0 * math.pi * f_nco * se_ts
            theta %= 2.0 * math.pi
            prev = rac
            valid_hist.append(valid)
        else:
            # SpeedEstimator_Skip
            tick += 1
            if miss_count < lost_timeout:
                miss_count += 1
            if seeded:
                theta += 2.0 * math.pi * f_int * se_ts
                theta %= 2.0 * math.pi
                valid = False
            else:
                valid = False
            if miss_count >= lost_timeout:
                seeded = False
                theta = 0.0
                f_int = 0.0
                z1r = z1i = z2r = z2i = 0.0
                peak = 0.0
                prev = 0.0
                tick = 0
                miss_count = 0
                last_tick = 0
                last_frac = 0.0
                have_last = False
                armed = False
                periods = []
                low_count = 0
                valid = False
                f_out = 0.0
            fs_est.append(0.0)
            valid_hist.append(False)

        out_hist.append(0.0 if not seeded
                        else f_out * 60.0 / (events * gear))

    tail = max(len(fs_est) // 2, 1)
    tail_f = [f for f in fs_est[tail:] if f > 0.0]
    tail_v = valid_hist[tail:]
    mean_f = sum(tail_f) / len(tail_f) if tail_f else 0.0
    return {
        "f_true": f_true,
        "seeded_at": seeded_at,
        "mean_f": mean_f,
        "valid_frac": sum(tail_v) / max(len(tail_v), 1),
        "speed": mean_f * 60.0 / (events * gear),
        "f_std": (sum((f - mean_f) ** 2 for f in tail_f) / max(len(tail_f), 1)) ** 0.5,
        "out_hist": out_hist,
    }


for nout in (30.0, 100.0):
    r = simulate(nout)
    chk(r["seeded_at"] is not None,
        "%.0frpm：过零粗捕获成功（%.3fs 播种）" % (nout, r["seeded_at"] or -1))
    chk(abs(r["mean_f"] - r["f_true"]) / r["f_true"] < 0.005,
        "%.0frpm：PLL锁定频率 %.3fHz（真值 %.3fHz）"
        % (nout, r["mean_f"], r["f_true"]))
    chk(r["valid_frac"] > 0.95,
        "%.0frpm：尾部有效比例 %.1f%%" % (nout, r["valid_frac"] * 100.0))
    chk(abs(r["speed"] - nout) < 0.15,
        "%.0frpm：换算输出轴 %.2frpm" % (nout, r["speed"]))

# 单拍/短时丢样不能把显示转速清零
r_drop = simulate(30.0, drop_every=37, drop_len=1)
tail_i = int(1.5 / se_ts)
chk(r_drop["seeded_at"] is not None and r_drop["seeded_at"] < 1.0,
    "30rpm+周期丢样：仍能完成粗捕获")
chk(min(r_drop["out_hist"][tail_i:]) > 0.0,
    "30rpm+周期丢样：锁定后输出不再间歇归零（最小 %.2frpm）"
    % min(r_drop["out_hist"][tail_i:]))
chk(abs(r_drop["out_hist"][-1] - 30.0) < 0.5,
    "30rpm+周期丢样：保持输出 %.2frpm" % r_drop["out_hist"][-1])

# 短时幅值不足（<500ms）只丢 valid，显示保持上次有效转速
r_dip = simulate(30.0, dip_windows=((1.5, 1.7),))
dip_i = int(1.5 / se_ts)
dip_j = int(1.7 / se_ts)
chk(min(r_dip["out_hist"][dip_i:dip_j]) > 0.0,
    "30rpm+200ms幅值不足：输出保持不清零（最小 %.2frpm）"
    % min(r_dip["out_hist"][dip_i:dip_j]))

# 原始 R 持续无效满 500ms 后才归零
r_lost = simulate(30.0, loss_after=1.5)
chk(max(r_lost["out_hist"][:int(1.5 / se_ts)]) > 0.0,
    "30rpm+持续丢样：丢样前有有效输出")
chk(r_lost["out_hist"][-1] == 0.0,
    "30rpm+持续丢样500ms后：输出归零")

# EMF播种兜底：三次谐波大于基波时不再依赖过零粗捕获
r_h3 = simulate(30.0, amp=0.3, harm3=2.0, emf_seed=True)
chk(r_h3["seeded_at"] is not None and r_h3["seeded_at"] < 0.01,
    "30rpm+三次谐波2倍+EMF播种：立即播种")
chk(abs(r_h3["mean_f"] - r_h3["f_true"]) / r_h3["f_true"] < 0.01,
    "30rpm+三次谐波2倍+EMF播种：PLL仍锁基波 %.2fHz（真值 %.2fHz）"
    % (r_h3["mean_f"], r_h3["f_true"]))
chk(r_h3["valid_frac"] > 0.9,
    "30rpm+三次谐波2倍+EMF播种：基波有效比例 %.1f%%"
    % (r_h3["valid_frac"] * 100.0))
chk(abs(r_h3["out_hist"][-1] - 30.0) < 0.5,
    "30rpm+三次谐波2倍+EMF播种：输出 %.2frpm" % r_h3["out_hist"][-1])

# 超过500ms的幅值不足会清状态；有EMF播种时下一拍就能重新锁上，不再大段为0
r_ed = simulate(30.0, dip_windows=((1.5, 2.3),), emf_seed=True)
tail_ed = r_ed["out_hist"][int(1.0 / se_ts):]
run = 0
max_run = 0
for v in tail_ed:
    if v == 0.0:
        run += 1
        max_run = max(max_run, run)
    else:
        run = 0
chk(max_run <= 1,
    "30rpm+800ms幅值不足+EMF播种：清状态后最长连续零输出 %d 拍" % max_run)

print("=== %d PASS / %d FAIL ===" % (ok, bad))
sys.exit(1 if bad else 0)
