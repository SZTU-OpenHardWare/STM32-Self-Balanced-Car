# -*- coding: utf-8 -*-
"""07G-a 定点化版的结构校验。

检查：
  * 07F 的平衡控制环仍是 07F 的 50ms/1ms 架构，PID/滤波参数为 1ms 版本；
  * 测速链已换成 02G 的 EMF+PLL 两段式架构；
  * 20kHz 电流环、TIM1 的 1ms/2ms/10ms/50ms 调度正确接上；
  * SpeedLoop 仍把 SpdAct 作为反馈，但来源改成 SenSpd；
  * 工程中无编码器，也没有残留的 SpeedObserver / 旧 RId 接口；
  * TIM1 ISR 可达函数中不再引用任何软浮点库；
  * 构建 0 Error / 0 Warning，关键符号在 map 中。
"""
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


def read(p):
    with open(os.path.join(ROOT, p), encoding="utf-8", errors="replace") as f:
        return f.read()


main = read("User/main.c")
cl = read("Hardware/CurrentLoop.c")
clh = read("Hardware/CurrentLoop.h")
re_c = read("Hardware/ResistanceEstimator.c")
re_h = read("Hardware/ResistanceEstimator.h")
se_c = read("Hardware/SpeedEstimator.c")
se_h = read("Hardware/SpeedEstimator.h")
pll_c = read("Hardware/MyPLL.c")
pll_h = read("Hardware/MyPLL.h")
emf_c = read("Hardware/MyEMFCalculator.c")
emf_h = read("Hardware/MyEMFCalculator.h")
hfi_c = read("Hardware/MyHFI.c")
hfi_h = read("Hardware/MyHFI.h")
sl = read("Hardware/SpeedLoop.c")
sl_h = read("Hardware/SpeedLoop.h")
balance_c = read("Hardware/Balance.c")
balance_h = read("Hardware/Balance.h")
att_c = read("Hardware/Attitude.c")
att_h = read("Hardware/Attitude.h")
timer = read("System/Timer.c")
key_c = read("Hardware/Key.c")
serial_c = read("Hardware/Serial.c")
serial_h = read("Hardware/Serial.h")
startup = read("Start/startup_stm32f10x_md.s")
project = read("Project.uvprojx")
log = read("_build_cli.log")
image_map = read("Listings/Project.map")

# ---------- 构建与镜像 ----------
m = re.search(r"(\d+) Error\(s\), (\d+) Warning\(s\)", log)
chk(m is not None and m.group(1) == "0" and m.group(2) == "0",
    "07G-a 编译：%s Error / %s Warning"
    % (m.group(1) if m else "?", m.group(2) if m else "?"))

for sym in ("SpeedEstimator_Init", "SpeedEstimator_SampleEmf",
            "SpeedEstimator_UpdateOneWheel",
            "SpeedEstimator_Update10ms", "SpeedEstimator_Tick1ms",
            "SpeedLoop_UpdateRamp", "SpeedLoop_ResetRamp",
            "MyPLL_Init", "MyPLL_Sample", "MyPLL_Update",
            "MyEMFCalculator_Init", "MyEMFCalculator_Sample",
            "MyEMFCalculator_CalcRpm", "MyHFI_Init", "MyHFI_AddToDuty",
            "ResistanceEstimator_Init", "ResistanceEstimator_Sample",
            "ResistanceEstimator_BackgroundTask",
            "SpeedLoop_Update", "Balance_Init", "SpeedLoop_PitchUpdate"):
    chk(sym in image_map, "%s 在最终 map 中" % sym)

# ---------- 工程文件 ----------
for f in ("SpeedEstimator.c", "SpeedEstimator.h",
          "MyEMFCalculator.c", "MyEMFCalculator.h",
          "MyPLL.c", "MyPLL.h",
          "MyHFI.c", "MyHFI.h",
          "ResistanceEstimator.c", "ResistanceEstimator.h",
          "SpeedLoop.c", "SpeedLoop.h", "Balance.c", "Balance.h"):
    chk(f in project, "Keil 工程包含 %s" % f)

chk("SpeedObserver.c" not in project and "SpeedObserver.h" not in project and
    "SpeedObserver_Update" not in image_map,
    "07G 工程与镜像不再包含 SpeedObserver")

code_all = main + cl + clh + re_c + re_h + se_c + se_h + sl + sl_h + balance_c + \
           pll_c + pll_h + emf_c + emf_h + hfi_c + hfi_h
chk("SpeedObserver" not in code_all,
    "源码中不再引用 SpeedObserver")
chk("InvFilter_CurrentSample" not in code_all and
    "Add_HFItoCCR" not in code_all and
    "RId_SetEnable" not in code_all and
    "RId_BackgroundTask" not in code_all and
    "RIdPhase" not in code_all and
    "Ra_mOhm" not in code_all,
    "旧 RId 接口/Ra_mOhm 已从 07G 清除")
chk("Encoder_Init" not in main and "Encoder_Get" not in main and
    "Encoder.c" not in project and "Encoder.h" not in project and
    "Encoder_Init" not in image_map,
    "07G 仍然完全无编码器")

# ---------- 07F 控制环保留 ----------
chk(re.search(r"#define\s+SL_TS_MS\s+50\b", sl_h) is not None,
    "速度环仍保持 07F 的 50ms")
chk(re.search(r"#define\s+SL_KP_Q12\s+5000\b", sl) is not None and
    re.search(r"#define\s+SL_KI_Q12\s+600\b", sl) is not None,
    "速度环 PID 仍保持 5000/600")
chk("SpdActL = SenSpdL;" in sl and "SpdActR = SenSpdR;" in sl,
    "SpeedLoop 的反馈 SpdAct 来自两段式 SenSpd")
chk("SpeedLoop_Update();" in main and "SlowDiv >= 50" in main,
    "50ms 慢任务仍调用 SpeedLoop_Update")
chk("SpdActL" in main and "SpdActR" in main and
    "SpeedLoop_PitchUpdate" in balance_c,
    "Balance 的 50ms 速度/位置环仍使用 SpdAct")
chk(re.search(r"MyPID_Init\(&PidSpd,\s*36764,\s*1024,\s*0,\s*BAL_SPD_OUT_MAX,\s*12\)",
              main) is not None,
    "直立速度环 vkp/vki 参数未改")
chk(re.search(r"#define\s+SL_ACCEL_RPM_S\s+100\b", sl_h) is not None and
    "SL_ACCEL_STEP_RPM" in sl_h and
    "SpdRefCmdL = SpeedLoop_RampRef" in sl and
    "MyPID_Compute(&PidSpdL, SpdRefCmdL" in sl,
    "速度指令非对称限速：加速100rpm/s、减速不限，PI使用限速后指令")
chk("SpeedLoop_UpdateRamp();" in main and
    "if (SpdLoopEn || BalEn)" in main and
    "((int32_t)SpdRefCmdL + SpdRefCmdR) / 2" in main and
    "SpeedLoop_ResetRamp();" in main,
    "速度环/直立环使用限速后指令，启停/倒地时清零")
chk(re.search(r"MyPID_Init\(&PidRate,\s*113,\s*1,\s*0,\s*BAL_CUR_MAX,\s*12\)",
              main) is not None and
    re.search(r"MyPID_Init\(&PidYaw,\s*819,\s*8,\s*0,\s*BAL_YAW_CUR_MAX,\s*12\)",
              main) is not None,
    "角速度环/转向环 Ki 恢复 1ms 版本（1/8）")

# ---------- 02G 测速架构已接入 ----------
chk("#include \"SpeedEstimator.h\"" in main and
    "#include \"SpeedEstimator.h\"" in cl,
    "main 和 CurrentLoop 使用 SpeedEstimator 接口")
chk("SpeedEstimator_Tick1ms();" in main and
    "SpdDiv ++;" in main and "SpdDiv >= 10" in main and
    "SpeedEstimator_Update10ms();" in main,
    "TIM1 1ms/10ms 调度：HF+EMF 平滑和两段式切换")

# ---------- TIM1 1ms / 原始节拍与滤波参数 ----------
chk(re.search(r"TIM_Period = 1000 - 1", timer) is not None,
    "TIM1 恢复 1ms（1kHz）中断周期")
chk(re.search(r"ATT_LPF_ALPHA_NUM\s+85\b", att_h) is not None and
    re.search(r"ATT_GYRO_INC_NUM\s+15929\b", att_h) is not None and
    re.search(r"ATT_ALPHA_BASE\s+30\b", att_h) is not None and
    re.search(r"ATT_CAL_SAMPLES\s+1000\b", att_h) is not None and
    "FwdAbsWindow[50]" in att_c and "FwdAbsSlidingAvg/=50" in att_c,
    "Attitude 恢复 1ms 版本：LPF α=85、陀螺积分15929、权重30、窗口/校准原值")
chk(re.search(r"BAL_LP_SHIFT\s+4\b", balance_h) is not None and
    re.search(r"LEAD_A_Q12\s+15\b", balance_c) is not None and
    re.search(r"LEAD_OMB_Q12\s+30\b", balance_c) is not None and
    re.search(r"LAG_A_Q12\s+16\b", balance_c) is not None and
    re.search(r"LAG_OMB_Q12\s+32\b", balance_c) is not None,
    "俯仰指令滤波/超前滞后恢复 1ms 原始系数")
chk("Count >= 20" in key_c and "Serial_JoyDiv ++" in serial_c and
    "Serial_CmdTimer --" in serial_c and "CurSampleBuf_L[100]" in main,
    "按键20ms、摇杆100ms、指令超时、电流100ms窗口恢复 1ms 节拍")
chk("(void)ResistanceEstimator_BackgroundTask();" in main and
    "SpeedEstimator_UpdateOneWheel(RIdMeanUL_mV, RIdMeanIL_mA," in main and
    "RIdMeanUR_mV, RIdMeanIR_mA," in main and
    "RIdR_mOhm);" in main,
    "电阻后台每 1ms 处理，2ms 窗平均 U/I 和在线 R 送 SpeedEstimator")
chk("PllDiv" not in main and
    main.count("SpeedEstimator_UpdateOneWheel(") == 1 and
    "if (MenuState == MENU_SPD_CTRL || MenuState == MENU_BAL)" in main,
    "TIM1 每 1ms 只调用一次 SpeedEstimator_UpdateOneWheel（左右交替）")
chk(se_c.count("MyEMFCalculator_CalcRpm(") == 2 and
    "SpeedSide ^= 1" in se_c and
    "SpeedEstimator_PllUpdate" not in se_c and
    "SpeedEstimator_UpdateEmfWindow" not in se_c,
    "每条 1ms 支路最多 2 次 CalcRpm，左右轮交替更新")
# 20kHz 电流环：采样、电阻窗口、Hfi 注入
chk("SpeedEstimator_SampleEmf(CurActL, CurActR, CurDutyL, CurDutyR);" in cl,
    "20kHz 中断调用 SpeedEstimator_SampleEmf")
chk("ResistanceEstimator_Sample(CurActL, CurActR, CurDutyL, CurDutyR);" in cl,
    "20kHz 中断调用 ResistanceEstimator_Sample")
chk("MyHFI_AddToDuty(HfiEnL, HfiEnR, &DutyL, &DutyR);" in cl and
    "SpeedEstimator_ResetSample();" in cl and
    "ResistanceEstimator_SetEnable(0);" in cl,
    "电流环按轮注入 HFI，复位清 EMF 采样，关闭时撤注入")

# 菜单启停
chk("ResistanceEstimator_SetEnable(0);" in main and
    "SpeedEstimator_Reset();" in main,
    "Menu_Enter 先撤注入并清 02G 测速状态")
chk(re.search(r"if \(State == MENU_SPD_CTRL \|\| State == MENU_BAL\)\s*\n"
              r"\s*\{\s*\n\s*HfiEnL = 1;.*\n\s*HfiEnR = 1;.*\n"
              r"\s*ResistanceEstimator_SetEnable\(1\);", main, re.S) is not None,
    "速度页/直立页打开 500Hz 注入")
chk("ResistanceEstimator_Init();" in main and "SpeedEstimator_Init();" in main,
    "上电初始化 ResistanceEstimator/MyHFI 和 SpeedEstimator")
chk("RIdL_mOhm" in main and "RIdR_mOhm" in main,
    "速度页显示新的在线 R 估计")

# ---------- 02G 测速参数/模块 ----------
chk(re.search(r"#define\s+SEN_SWITCH_RPM\s+220\b", se_h) is not None and
    re.search(r"#define\s+SEN_SWITCH_HYST_RPM\s+20\b", se_h) is not None and
    re.search(r"#define\s+SEN_SWITCH_CONFIRM_TICKS\s+5\b", se_h) is not None,
    "两段式阈值/迟滞/确认：220/200rpm，5拍")
chk("sw = (int32_t)HfSpd;" in se_c and "sw = (int32_t)PllSpd;" in se_c,
    "两段式切换分别用 HF+EMF 轮速和 PLL 轮速判断")
chk("MyPLL_IsValid" in pll_c and "MyPLL_IsValid(&SpeedEst[0].pll)" in se_c and
    "MyPLL_IsValid(&SpeedEst[1].pll)" in se_c and
    "!PllValid ||" in se_c and "*Out = HfSpd;" in se_c,
    "PLL 仅在有效锁定时才能切入；失锁/无效时输出先回退 HF+EMF，模式 5 拍后切回")
chk("MyPLL_AlphaTable.h" in pll_c and "kMyPLLAlphaQ15" in pll_c and
    "expf(" not in pll_c[pll_c.find("MyPLL_CalcAlphaQ15"):pll_c.find("MyPLL_SetFilterCutoffs")],
    "PLL 高通/低通系数改为查表，2ms 中断里不再调用 expf")
chk("HfiEnL = (SenModeL == 0) ? 1 : 0;" in se_c and
    "HfiEnR = (SenModeR == 0) ? 1 : 0;" in se_c,
    "PLL 模式按轮关闭 HFI，HF+EMF 轮保留")
chk(re.search(r"#define\s+EP_FREQ_Q4_MIN\s+160\b", pll_h) is not None and
    re.search(r"#define\s+EP_PLL_KP_MUL\s+5\b", pll_h) is not None and
    re.search(r"#define\s+EP_PLL_KI_MUL\s+1005\b", pll_h) is not None and
    "int16_t MyPLL_GetOutputRpm" in pll_h and
    "float" not in pll_h and "float" not in pll_c and
    "fabsf(" not in pll_c and "expf(" not in pll_c,
    "MyPLL 改为 Q4/Q12 定点实现，PLL 运行期无 float/expf/fabsf")
chk(re.search(r"\bCurAvg_L\b", main) is None and
    re.search(r"\bCurAvg_R\b", main) is None and
    "ADC_RawToCurrentA(ADC_CURRENT_LEFT" in main,
    "100 点平均电流的浮点换算移出 TIM1 ISR，只在主循环显示时转换")
chk("MyPLL_Atan2Q12" in pll_c and "atan2f(" not in pll_c and
    "kSinQuarter" in pll_c and "MyPLL_LoopUpdate" in pll_c,
    "MyPLL 用整数 CORDIC 鉴相，2ms 中断内不再调用 atan2f 软浮点")
chk(re.search(r"#define\s+SPD_FILT_SHIFT\s+3\b", se_c) is not None,
    "HF+EMF 低速滤波恢复 1ms/>>3（τ≈7ms）")
chk(re.search(r"#define\s+PLL_RUN_RPM\s+120\b", se_h) is not None and
    "PllRun" in se_c,
    "低速/静止时按轮门控 20kHz EMF/PLL 计算，到 120rpm 才预启动")
chk("EMF_RC_A_Q8" in emf_h and "EMF_PLL_L_COMP" in emf_h and
    "EMF_RA_MOHM_L" in emf_c and "EMF_L_UH_L" in emf_c,
    "MyEMFCalculator 包含 RC 逆滤波、L 补偿和 R/L/Ce 选择")
chk("ResistanceEstimator_ProcessChannel" in re_c and
    "ResistanceEstimator_ProcessBlock" in re_c and
    "ResistanceEstimator_BackgroundTask" in re_c,
    "ResistanceEstimator 包含 40 点 RL 最小二乘和 2ms 后台")
chk("MyHFI_AddToDuty" in hfi_c and "HfiEnL" in hfi_c and "HfiEnR" in hfi_c,
    "MyHFI 按左右轮独立叠加注入")

# ---------- 串口摇杆：固定 0.1s 处理，中断只存最新完整包 ----------
chk(re.search(r"#define\s+SER_JOY_PERIOD_MS\s+100\b", serial_h) is not None,
    "串口摇杆处理节拍固定为 0.1s（SER_JOY_PERIOD_MS=100）")
chk("Serial_JoyTick();" in main and "Serial_JoyDueGet()" in main and
    "Serial_GetJoystick(&CmdSpd, &CmdYaw)" in main,
    "main 的 1ms 中断调用 Serial_JoyTick，主循环每 0.1s 用 Serial_JoyDueGet 取一次摇杆")
chk("Serial_JoyPacket" in serial_c and "Serial_JoyFlag" in serial_c and
    "Serial_PacketIsJoystick" in serial_c,
    "USART1 中断把摇杆包单独存到最新一包缓冲，不被未取走的旧包挡住")
chk("Serial_JoyRxCnt" in serial_c and "Serial_JoyRxCnt" in serial_h and
    "Serial_JoyRxCnt" in main and "else if (ch == '[')" in serial_c,
    "摇杆接收计数可见，且包内再次遇到 '[' 会丢弃残包重新对齐")
chk("SerDiv += 1;" in main and "if (SerDue)" in main and
    "Serial_SendScope(" in main,
    "示波帧恢复40Hz节拍（25ms），用TXE中断非阻塞发送并留出帧间空闲")
chk("Pitch%+05d Ref%+05d" in main and
    "Cmd%+05d P%+05d" in main and
    "Serial_SendScope((int16_t)(((int32_t)SpdRefCmdL + SpdRefCmdR) / 2)," in main and
    "(int16_t)(((int32_t)SpdActL + SpdActR) / 2));" in main and
    "Serial_SendScope(int16_t Target, int16_t Speed)" in serial_c and
    "Serial_SendScope(int16_t Target, int16_t Speed)" in serial_h,
    "OLED 显示角度指令 Ref/前级 Cmd/P；串口发送目标/实际转速(rpm)两列")
chk("static void Balance_ClearCommandState" in main and
    main.count("Balance_ClearCommandState();") >= 5 and
    "SpdCmdRaw = 0;" in main and "SpdCmdQ4 = 0;" in main and
    "PosCmdRaw = 0;" in main and "BalThetaRef = 0;" in main,
    "进入/退出直立页、启停、倒地保护都清 Cmd/P/Ref/SpdCmdQ4，重进不显示旧值")
chk("ch == '[' && Serial_RxFlag" not in serial_c and
    "if (ch == '[')" in serial_c,
    "接收状态机不再因 Serial_RxFlag 未清零而拒绝新包头")

chk("Serial_SendScope(" in main and 'printf("[plot' not in main and
    "MainDead = (MainStaleCnt >= 500)" in main,
    "示波帧改为 TXE 中断非阻塞发送，主循环不再阻塞等 printf；LED 同时指示主循环存活")

# ---------- TIM1 ISR 不再进入软浮点 ----------
map_refs = {}
map_float = {}
for line in image_map.splitlines():
    mm = re.match(r"\s*(\S+?)\((.+?)\) refers to (\S+?)\((.+?)\) for (\S+)", line)
    if mm:
        src = mm.group(1) + ":" + mm.group(2)
        dst = mm.group(3) + ":" + mm.group(4)
        sym = mm.group(5)
        map_refs.setdefault(src, set()).add(dst)
        if sym.startswith("__aeabi_f") or sym.startswith("__aeabi_i2f") or \
           sym.startswith("__aeabi_f2i") or sym.startswith("__aeabi_cf"):
            map_float.setdefault(src, set()).add(sym)


def reachable(root):
    seen = set()
    stack = [root]
    while stack:
        n = stack.pop()
        if n in seen:
            continue
        seen.add(n)
        stack.extend(map_refs.get(n, ()))
    return seen


tim1_float = []
for fn in reachable("main.o:i.TIM1_UP_IRQHandler"):
    if fn in map_float:
        tim1_float.append((fn, sorted(map_float[fn])))
chk(not tim1_float,
    "TIM1_UP_IRQHandler 可达函数全部为整数/定点，无 __aeabi_f* 调用"
    + ("（剩余：%s）" % tim1_float[:3] if tim1_float else ""))

# ---------- 中断嵌套栈 ----------
chk(re.search(r"Stack_Size\s+EQU\s+0x00001000\b", startup) is not None,
    "中断嵌套栈已扩到 4KB（main 536B + TIM1 296B + DMA 116B + 异常压栈）")

print("=== %d PASS / %d FAIL ===" % (ok, bad))
sys.exit(1 if bad else 0)
