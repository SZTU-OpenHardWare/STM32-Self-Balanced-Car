# 02G 完全无编码器测速 + 两段式无感速度环

从 02F 复制，去掉编码器，把当前两段式无感测速直接用于速度环反馈：

- **工程中完全移除编码器**：
  - `Encoder.c/.h` 已删除，Keil 工程不再包含编码器文件；
  - 不初始化编码器、不在 1ms 中断里读取 TIM2/TIM4；
  - 速度环反馈改为 `SenSpd`（`SpdAct = SenSpd`）；
  - 两段式切换也只用上一拍 `SenSpd`，不依赖编码器；
- **无感测速算法仍模块化**：
  - `MyHFI.c/.h`：500Hz ±360CCR 方波注入、相位推进和按轮使能；
  - `ResistanceEstimator.c/.h`：20kHz 采样/RC 逆滤波、40 点 RL 最小二乘、
    在线 R 和 2ms 平均 U/I；
  - `MyPLL.c/.h`：5kHz 正交 PLL 内核（EMF 高通/低通、NCO 混频、
    I/Q 两级低通、PI 环路、粗估频率一致性保护）；
  - `MyEMFCalculator.c/.h`：20kHz 瞬时 EMF 采样（RC 逆滤波、R/L 补偿、
    4 点平均）和 2ms 平均 EMF 转速换算；
  - `SpeedEstimator.c/.h`：HF+EMF 低速测速、宏 R 粗估、两段式切换，
    以及 MyEMFCalculator/MyPLL 的调度；
- 02D 的 **EMF + 高频注入在线 R** 测速保留为 `HfEmfSpd`，只用于无感低速段；
- 无感测速做成**两段式**：
  - 输出轴转速 **> 200rpm**：切到 `EMF+PLL`；
  - 输出轴转速 **< 180rpm**：切回 `HF+EMF`；
  - 200/180rpm 迟滞避免无感切换在阈值附近来回跳；
  - **左右轮各自维护模式**，互不影响；
- `EMF+PLL` 模式的那一轮**关闭自己的 500Hz HFI**，避免注入干扰 PLL；
  `HF+EMF` 模式的那一轮保留 HFI。两轮各自独立控制。
- PLL 的 EMF 基础公式使用 `Motor.h` 的宏定义电阻 `EMF_RA_MOHM_L/R`：
  `U_armature - I_armature × R_macro`，再补 L 项抵消 500Hz 注入残差；
- PLL 的 **6 次谐波频率粗估**仍用 2ms 平均反电动势幅值，但电阻改用
  `EMF_RA_MOHM_L/R` 宏，不使用 HFI 在线测电阻；粗估频率用于设置
  EMF 高通（0.8×）和新增的 EMF 低通（1.5×），也用于 PLL 播种/判方向；
- OLED 显示 `RefRPM/ActRPM/Pin/Pout/SenRPM/Mode`，没有编码器列；
- 串口当前发送 `[plot,左Ref,左Sen,右Sen,左CurAct,右CurAct]`，没有编码器列。
- 遥控器和按键速度指令经 `SpdCmd → SpdRef` 限速，最大变化率 **100rpm/s**（输出轴）。

## 一、和 02F 的关系

| | 02F | 02G |
|---|---|---|
| 速度环反馈 | 编码器 EncSpd | **两段式无感 SenSpd** |
| 两段式切换依据 | 编码器 EncSpd | **上一拍 SenSpd** |
| 编码器 | 50ms 采样，用于反馈/切换/显示 | **完全移除（文件/初始化/中断/显示列）** |
| 串口列 | Enc+Sen | **左Ref+左Sen+右Sen+左CurAct+右CurAct（5 列数据）** |
| OLED 速度反馈行 | EncRPM | **ActRPM（SpdAct）** |
| R 在线估计 | 500Hz 注入 + 2ms RL 最小二乘 | 保留；仅 HF+EMF 轮注入 |

## 二、速度环：两段式无感反馈

```text
SpeedEstimator_Update10ms()
  ├─ 2ms/10ms 无感测速结果 → SenSpd
  └─ 两段式切换（上一拍 SenSpd，200/180rpm 迟滞、5 拍确认）
                         │
                         ▼
                 SpeedLoop_Update() 每 10ms
                 SpdCmd →[100rpm/s 限速]→ SpdRef
                 SpdAct = SenSpd → 速度 PI
                         │
                         ▼
                    CurRefL/R
```

- `SpdActL/R = SenSpdL/R`，速度 PI 仍按 10ms 节拍运行；
- 遥控器和按键只写目标 `SpdCmdL/R`；`SpeedLoop_Update()` 每 10ms 让
  `SpdRefL/R` 向目标最多变化 `SL_REF_STEP_RPM=1rpm`，即输出轴最大
  **100rpm/s**，再把这个平滑后的给定送入速度 PI；
- 单次按键步进指令（当前 `main.c` 为 ±100rpm）约 1s 走完；OLED 的 `RefRPM` 和串口的
  `Ref` 列显示的是平滑后的 `SpdRef`；进入/退出速度页时目标和给定同时清零；
- 超时保护把目标清 0 时也走同一斜坡；K4/菜单退出会直接关闭速度环和
  电流环，不等待斜坡结束；
- 10ms 中断里先调用 `SpeedEstimator_Update10ms()` 更新 `SenSpd`，再调用
  `SpeedLoop_Update()`，因此 PI 用的是同一拍的新无感反馈；
- 02D 的 `EmfSpd → 一阶低通 → SpdFilt` 已移到 `SpeedEstimator`：
  `SpeedEstimator_UpdateEmfWindow()` 每 2ms 更新原始 EmfSpd，
  `SpeedEstimator_Tick1ms()` 每 1ms 平滑，`SpeedEstimator_Update10ms()`
  每 10ms 转换成 `HfEmfSpdL/R`；
- 进入速度页时 `SpeedEstimator_Reset()` 把 EMF 平滑器锚到当前原始 `EmfSpd`，
  不再由 `SpeedLoop_SetEnable()` 处理；
- 速度环现在直接使用无感测速，因此会受 R/Ce 标定、PLL 锁定状态和
  200/180rpm 模式切换的影响；上板前需要重新确认速度 PI 整定。

## 三、两段式无感测速

模式定义：

- `SenMode = 0`：`HF+EMF`，即 02D 的旧 `HfEmfSpd`；
- `SenMode = 1`：`EMF+PLL`，即 `PllSpd`；
- 左右轮使用各自的 `SenModeL/R`、确认计数和 `SenSpdL/R`。

阈值与切换：

```text
|输出轴转速| > 200rpm → EMF+PLL
|输出轴转速| < 180rpm → HF+EMF
```

02G 没有编码器，切换只用上一拍已选中的无感转速 `SenSpd`：

- 当前模式为 HF+EMF 时，`SenSpd` 高于 200rpm 才切换到 EMF+PLL；
- 当前模式为 EMF+PLL 时，`SenSpd` 低于 180rpm 才切回 HF+EMF；
- 跨阈值后连续 **5 拍（速度环 10ms 节拍下约 50ms）** 才真正切换，
  两轮独立；
- 切换判断和速度环反馈共用 `SenSpd`，不再有编码器参与。

选中的无感转速写入 `SenSpdL/R`，它现在既是两段式结果，也是速度环反馈。
因为 `SenSpd` 同时参与切换判断，200/180rpm 迟滞用于避免两段结果在阈值
附近来回跳；如果两段结果差异大于迟滞带，仍需调整速度环带宽或切换阈值。

HFI 开关也按轮独立：

- `SenMode = 0`（HF+EMF）：`HfiEn = 1`，该轮继续叠加 500Hz ±360CCR 方波；
- `SenMode = 1`（EMF+PLL）：`HfiEn = 0`，该轮注入幅度变成 0；
- 两轮都进入 PLL 段时，整机没有 500Hz HFI；一高一低时只有低速轮有 HFI。

`CurrentLoop.c` 只通过 `MyHFI_AddToDuty()` 叠加注入；`MyHFI` 内部用
`HfiEnL/R` 逐轮选择 `±HFI_INJ_CCR` 或 0，并推进 500Hz 相位。
注入使能与 `ResistanceEstimator_SetEnable()` 同步，所以注入相位和
2ms 电阻窗口始终对齐。`ResistanceEstimator_BackgroundTask()` 每处理完
一个 2ms 窗返回 1，给出平均 U/I 和在线 R；main 再调用
`SpeedEstimator_UpdateEmfWindow()` 更新 `HfEmfSpd` 和 PLL 粗估。
PLL 的粗估和方向不读在线 R，而用 2ms 平均 U/I + `EMF_RA_MOHM_L/R` 宏。

## 四、PLL 用的反电动势

基础公式按要求：

```text
E_base = U_armature - I_armature × R_macro
```

低速轮仍开 500Hz 注入，切换前/两轮混合模式时 PLL 轮也可能短暂看到注入；
若直接用 20kHz 瞬时 `U - I×R`，会残留 `L·di/dt` 的注入分量。因此 02G 的
PLL 观测在 `E_base` 之后再减：

```text
E = U - R_macro × I - L_macro × di/dt
```

`R` 用 `EMF_RA_MOHM_L/R`，`L` 用 `EMF_L_UH_L/R`。`MyEMFCalculator.h` 里的
`EMF_PLL_L_COMP=0` 可关闭 L 补偿（严格只用 `U-I×R`）；默认 `1`。

电流采样有 100µs 一阶 RC，因此先做 20kHz 逆滤波：

```text
y[n] = a·y[n-1] + (1-a)·x[n]       a = exp(-Ts/τ) = exp(-0.5)
x[n] = (y[n] - a·y[n-1]) / (1-a)
```

固件用 Q8 定点：`a≈155/256`、`1/(1-a)≈651/256`，再算平均电流和
电流差分得到电阻/电感压降。

采样链路：

```text
20kHz 电流环 → SpeedEstimator_SampleEmf()
                  ├─ MyEMFCalculator_Sample()
                  │    ├─ 100µs RC 逆滤波
                  │    ├─ E = U - I×R_macro - L×di/dt
                  │    └─ 4 点平均 → 5kHz 平均 EMF
                                  ↓
                          MyPLL.c 的 MyPLL_Sample()
                         ├─ EMF 高通：0.8 × 粗估 6 次谐波频率
                         ├─ EMF 低通：1.5 × 粗估 6 次谐波频率
                         ├─ NCO 正交下变频
                         └─ I/Q 两级 150Hz 低通
                                  ↓
TIM1 1ms 中断里每 2ms：SpeedEstimator_PllUpdate()
  ├─ 2ms 平均 U/I + R_macro 粗估输出轴 rpm
  ├─ rpm → f6_coarse，更新 EMF 高通/低通截止
  ├─ 未播种时用该粗估 rpm 给初值
  ├─ atan2(Q/I) 相位误差
  ├─ 二型 PI：fn=25Hz，ζ=0.8
                                  ↓
                             PllSpdL/R
```

PLL 参数（宏定义在 `MyPLL.h`）：

| 宏 | 值 | 说明 |
|---|---:|---|
| `EP_SAMPLE_HZ` | 5000 Hz | 20kHz/4 混频采样率 |
| `EP_LOOP_TS_S` | 0.002 s | 环路更新周期 |
| `EP_EMF_HPF_HZ` | 150 Hz | 未播种/失锁时的 EMF 高通回退值 |
| `EP_EMF_HPF_RATIO` | 0.8 | 高通截止 = 0.8 × 粗估 6 次谐波频率 |
| `EP_EMF_LPF_RATIO` | 1.5 | 新增 EMF 低通截止 = 1.5 × 粗估 6 次谐波频率 |
| `EP_PD_LP_HZ` | 150 Hz | I/Q 两级低通 |
| `EP_LOOP_FN_HZ` | 25 Hz | PLL 自然频率（由 12Hz 提高，用于跟踪快速加减速） |
| `EP_LOOP_ZETA` | 0.8 | 阻尼比 |
| `EP_COARSE_GUARD_LO` | 0.75 | 频率一致性保护下限：f_est < 0.75×f6_coarse |
| `EP_COARSE_GUARD_HI` | 1.35 | 频率一致性保护上限：f_est > 1.35×f6_coarse |
| `EP_COARSE_GUARD_TICKS` | 5 | 连续 5 个 2ms 拍（10ms）越界才重新播种 |
| `EP_FREQ_MIN_HZ` | 10 Hz | 最低 6 次谐波频率 |
| `EP_FREQ_MAX_HZ` | 1400 Hz | 最高换向频率 |
| `EP_EVENTS_PER_REV` | 6 | 每转子转换向事件数 |
| `EP_LOCK_AMP_MV` | 10 mV | I/Q 幅值门限 |
| `EP_SEED_MIN_RPM` | 60 rpm | 宏 R 的 EMF 粗估高于此值才给 PLL 播种 |

EMF 截止频率不是固定值。`SpeedEstimator_UpdateEmfWindow()` 每 2ms 用
`ResistanceEstimator` 给出的 40 点同步平均端电压、电流和 `Motor.h` 宏电阻
粗算输出轴转速：

```text
n_coarse = (U_avg - I_avg × R_macro) / Ce
f6_coarse = |n_coarse| × 6 × 9.27666 / 60
```

该结果送 `MyPLL_SetCoarseRpm()`，同时更新：

```text
EMF 高通截止 = 0.8 × f6_coarse
EMF 低通截止 = 1.5 × f6_coarse
```

粗估不使用 HFI 在线测电阻；`HfEmfSpd` 的在线 R 通路只保留给
`<200rpm` 的 HF+EMF 低速段。PLL 的播种和输出方向也改用该粗估转速，
不再读 `HfEmfSpd`。PLL 环路自己的 `f_est` 不参与滤波器截止，避免
截止频率依赖环路自身锁定结果。

例如：

- 输出轴 200rpm：6 次谐波 185.5Hz，高通 ≈148.4Hz、低通 ≈278.3Hz；
- 输出轴 600rpm：6 次谐波 556.6Hz，高通 ≈445.3Hz、低通 ≈834.9Hz；
- 输出轴 900rpm：6 次谐波 834.9Hz，高通 ≈667.9Hz、低通 ≈1252.4Hz。

未播种/失锁时使用 `EP_EMF_HPF_HZ=150Hz` 回退，低通取 1.5 倍即
225Hz，避免低次谐波进入下变频支路。粗估频率无效时保持上一次合法
截止值，不会清掉 PLL 当前锁定状态。

### 快速加减速与错误谐波保护

速度平稳时 PLL 可以跟踪 6 次换向谐波；速度变化率过大时，PLL 的
初始 12Hz 环路带宽跟不上升速，可能出现相位滑移、锁定到 3 次/12 次
等非目标谐波，甚至失锁。02G 做两层处理：

1. `EP_LOOP_FN_HZ` 从 12Hz 提高到 25Hz，提高加减速期间的频率跟踪能力；
2. 增加粗估频率一致性保护：每个 2ms 更新都检查
   `f_est` 是否在 `[EP_COARSE_GUARD_LO, EP_COARSE_GUARD_HI] × f6_coarse`
   内。连续 `EP_COARSE_GUARD_TICKS` 拍越界，就把 NCO 频率直接重置到
   宏 R 粗估频率，并清相位/IQ 重新捕获。这既能把锁错谐波拉回 6 次谐波，
   也能在加减速跟丢后快速恢复。

模型校验覆盖 1000/5000/8000Hz/s 的 6 次谐波升速（粗估误差 ±5%），
以及初始播种在 0.5×/2.0× 错误谐波时的恢复。

频率换算：

```text
n_out = f_pll × 60 / (EP_EVENTS_PER_REV × EP_GEAR_RATIO)
```

PLL 输出为速度幅值，方向取宏定义 R 的 EMF 粗估转速符号；如果实测
EMF 基波周期数不是 6，需要改 `EP_EVENTS_PER_REV`。

## 五、OLED 与蓝牙串口

速度界面：

```text
Speed Ctrl 02G
RefRPM :L+0000 R+0000
ActRPM :L+0000 R+0000
Pin  L+00.00 R+00.00W
Pout L+00.00 R+00.00W
SenRPM :L+0000 R+0000
Mode   :L H R P
K2+10 K3-10 K4:Q
```

- `ActRPM`：速度环实际反馈 `SpdAct`，现在等于两段式 `SenSpd`；
- `Pin`（第4行）：左右轮输入功率分别显示，`P_in = 12.6V × (CurDuty/3600) × (CurAct/1000)`，单位 W；
- `Pout`（第5行）：左右轮输出功率分别显示，`P_out = 转子角速度(rad/s) × 9.55 × CeSaved × (CurAct/1000)`，单位 W；
  其中转子角速度 = `SenSpd × 减速比 × 2π/60`，`CeSaved` 单位 V/转子rpm；
- `SenRPM`：两段式选中的无感转速，也是速度环反馈；
- `Mode`：`H` 表示 HF+EMF，`P` 表示 EMF+PLL，左右独立。

原速度界面第4/5行的 `EMF+HF`、`PLLrpm` 已让位给 `Pin`、`Pout`；
两段中间测速值仍保留在 `HfEmfSpdL/R`、`PllSpdL/R` 变量中，只是在 OLED 上
不再显示。输入功率的 CCR 用 `CurDutyL/R`（含注入后的实际总 CCR），电流
用 20kHz 实际采样 `CurActL/R`；左右轮分别计算、分别显示，可正可负。

蓝牙串口当前实际发送 5 列数据：

```text
[plot,左Ref,左Sen,右Sen,左CurAct,右CurAct]
```

速度单位输出轴 rpm，电流单位 mA。左 `Ref` 是速度环实际使用的平滑后目标
`SpdRefL`；`Sen` 是两段式选中的无感转速；`CurAct` 是 20kHz 采样的实际电流。
五列数据帧约 31 字节（负值/超千位会变宽），9600 下约 32ms，发送节拍仍为
`SER_PERIOD_MS=60`。

## 六、构建与验证

Keil ARMCC V5.06 update 5：

```text
Program Size: Code=29410 RO-data=3382 RW-data=272 ZI-data=4272
0 Error(s), 0 Warning(s)
```

校验脚本：

```text
python _verify_02g.py
=== 136 PASS / 0 FAIL ===
```

脚本检查：02G 已完全移除编码器（源文件、工程、镜像、初始化/读取、
显示/串口列都没有 Encoder）；速度环反馈为 `SpdAct = SenSpd`；10ms
顺序为先更新 `SenSpd` 再跑速度 PI；两段式切换用上一拍 `SenSpd`；
`SpeedLoop` 做速度给定平滑和速度 PI；PLL 不直接写 `SpdAct/CurRef`；
无感测速模块、MyPLL/MyEMFCalculator 拆分、PLL 捕获和快速升速/错误谐波
恢复模型、速度给定 100rpm/s 限速、五列串口示波帧、OLED 输入/输出功率
显示仍全部通过。

## 七、注意

1. `SpdAct` 现在是两段式无感 `SenSpd`；`HfEmfSpd`/`PllSpd` 是两段各自的
   候选结果，`SenSpd` 是速度环真正使用的反馈，不要混用。
2. 速度环仍是 10ms PI，但反馈改为无感测速后噪声、R/Ce 标定误差和
   200rpm 模式切换都会直接进入速度环，原来的 PI 参数未必仍然合适，
   上板需要重新确认 `Kp/Ki`。
3. 两段式阈值以 `SEN_SWITCH_RPM=200` 和 `SEN_SWITCH_HYST_RPM=20` 为准：
   >200rpm 进 PLL、<180rpm 回 HF+EMF，切换判断和速度环反馈共用上一拍
   `SenSpd`，连续 5 拍确认。
4. 500Hz 注入按轮开关：HF+EMF 轮开，PLL 轮关；RId 的 2ms 平均/后台在
   `ResistanceEstimator` 中，仍给 `HfEmfSpd` 低速段提供在线 R。PLL 的粗估
   只用宏定义 R，不读在线 R；PLL 的 `U-IR` 默认仍补 L·di/dt 并做 100µs
   RC 逆滤波，以兼容模式切换过渡和混合轮工况。
   进入 R Test 时强制把两轮 HFI 打开，避免从速度页退出后 `HfiEn=0`
   导致 R 不注入。
5. PLL 输出经 `SenSpd` 作为速度环反馈；PLL 失锁时高速段反馈会变 0，
   速度环没有编码器兜底，会直接失去反馈。上板必须确认频率一致性保护和
   重新播种逻辑工作正常。
6. 上板先看 `ISRTime`、`Mode` 在 200rpm 的左右切换、PLL 是否锁在
   6 次谐波；PLL 方向按宏 R 的 EMF 粗估符号，频率按 6 事件/转换算，
   若基波周期数不同需改 `EP_EVENTS_PER_REV`。
7. 快速加减速仍出现锁错谐波时，优先调 `EP_LOOP_FN_HZ`；粗估频率一致性
   保护的窗口 `EP_COARSE_GUARD_LO/HI` 不能窄于宏 R 粗估本身的最大误差，
   确认拍数 `EP_COARSE_GUARD_TICKS` 太小会把噪声当成锁错谐波。

## 八、文件入口

- [Hardware/MyHFI.c](Hardware/MyHFI.c)：500Hz ±360CCR 方波注入、相位推进、按轮使能
- [Hardware/MyHFI.h](Hardware/MyHFI.h)：HFI 注入幅度/周期和接口
- [Hardware/ResistanceEstimator.c](Hardware/ResistanceEstimator.c)：RC 逆滤波、RL 最小二乘、在线 R、2ms 平均 U/I
- [Hardware/ResistanceEstimator.h](Hardware/ResistanceEstimator.h)：RId 宏、在线 R 和平均 U/I 接口
- [Hardware/MyPLL.c](Hardware/MyPLL.c)：5kHz 正交 PLL 内核、EMF 高通/低通、PI 环路
- [Hardware/MyPLL.h](Hardware/MyPLL.h)：PLL 参数、状态和 API
- [Hardware/MyEMFCalculator.c](Hardware/MyEMFCalculator.c)：20kHz 瞬时 EMF、RC 逆滤波、4 点平均、2ms 平均 EMF 转速
- [Hardware/MyEMFCalculator.h](Hardware/MyEMFCalculator.h)：EMF 参数、状态和 API
- [Hardware/SpeedEstimator.c](Hardware/SpeedEstimator.c)：HF+EMF、宏 R 粗估、两段式切换
- [Hardware/SpeedEstimator.h](Hardware/SpeedEstimator.h)：无感测速参数/接口
- [Hardware/SpeedLoop.c](Hardware/SpeedLoop.c)：速度给定 100rpm/s 平滑 + 速度环 PI
- [Hardware/CurrentLoop.c](Hardware/CurrentLoop.c)：20kHz 电流环、调用电阻/EMF 采样接口
- [Hardware/Motor.c](Hardware/Motor.c)：电机驱动；Motor.h 保留 R/L/Ce 参数宏
- [User/main.c](User/main.c)：菜单与 1ms/2ms/10ms 调度、OLED、串口帧
- [Hardware/Serial.c](Hardware/Serial.c)：当前 5 列 Ref+Sen+CurAct 示波帧
- [_verify_02g.py](_verify_02g.py)：无编码器结构、PLL 捕获与快速升速校验
