# 02E 高频注入测电阻 + PLL 测低速

在 02D 基础上新建的验证工程：

- 500 Hz 注入继续用于在线估计电枢电阻 `R`，2 ms 一个 RL 最小二乘结果；
- 新增 `ResistanceEstimator`：把原始 R 拆成慢直流 `R_dc` 和交流分量 `R_ac`；
- 新增 `SpeedEstimator`：把 `R_ac` 送正交相干 PLL，估算换向纹波频率和输出轴转速；
- **PLL 转速只显示 / 发串口，不进入速度闭环**；
- 速度环反馈仍是 02D 的 EMF+高频注入测速 `SpdAct`，`SpeedLoop.c` 的逻辑未改。

## 一、数据通路

```text
20 kHz 电流环 + 500 Hz ±360 CCR 注入
        │
        └─ 40 点 RL 最小二乘（2 ms）
                │
                ├─ 16 ms 平滑 R ──> EMF 测速（速度环反馈，保持 02D 行为）
                │
                └─ 原始 R（2 ms，未经平滑）──> ResistanceEstimator
                                                   ├─ R_dc
                                                   └─ R_ac
                                                        │
                                                        v
                                                SpeedEstimator（正交 PLL）
                                                        │
                                                        ├─ f_ripple（Hz）
                                                        ├─ PllSpdL/R（输出轴 rpm）
                                                        └─ 只给 OLED / 串口观测
```

关键点：**不能拿 02D 的 16 ms 平滑 R 去做 PLL**。16 ms 低通在 30 rpm 对应的
约 27.8 Hz 处已经把它衰减到 0.21 左右，在更低转速则会把换向纹波直接放进
EMF；所以 02E 从 `CurrentLoop` 额外导出未经平滑的 2 ms 原始 R。

## 二、ResistanceEstimator.c/.h

输入是 `CurrentLoop` 每 2 ms 给出的原始 R（单位 mΩ），输出：

- `r_dc_ohm`：一阶低通后的慢均值，用于高通基线；
- `r_ac_ohm`：`LPF(raw - R_dc)`，送 SpeedEstimator。

参数：

| 宏 | 值 | 含义 |
|---|---:|---|
| `RE_SAMPLE_TS_S` | 0.002 s | 原始 R 更新周期 |
| `RE_HPF_HZ` | 0.2 Hz | 高通转折，去掉慢直流/温漂 |
| `RE_LPF_HZ` | 150 Hz | 低通转折，压噪声，覆盖 100 rpm 以下换向频率 |

一阶离散系数：

```text
alpha = 1 - exp(-2*pi*fc*Ts)
R_dc += alpha_hp * (raw - R_dc)
R_ac += alpha_lp * ((raw - R_dc) - R_ac)
```

初始化或切菜单时用冷态电阻宏（左 2650 mΩ、右 2820 mΩ）作为 `R_dc` 初值。
这里只做过滤，不做 R 的 RL 最小二乘；RL 估计仍在 `CurrentLoop.c` 中。

## 三、SpeedEstimator.c/.h

### 1. 自动粗捕获

`SE_AUTO_SEED=1` 时，PLL 上电/复位不依赖已知转速：

1. 在 `SE_SEED_HYST_OHM=0.15 Ω` 迟滞下检测 `R_ac` 的正向过零；
2. 连续记录 3 个周期，要求相邻周期差不超过 `SE_SEED_PERIOD_TOL=20 %`；
3. 同时要求 `R_ac` 的峰值超过 `SE_SEED_MIN_PEAK_OHM=0.2 Ω`；
4. 满足后把 NCO 频率置为粗测频率 `f_seed = 1/(T_avg*Ts)`，清鉴相器状态，转入闭环。

粗捕获只是给 PLL 一个初值，之后仍由 PLL 细跟踪。若需要在固定转速下
直接测试，也可把 `SE_AUTO_SEED` 改成 0，用 `SE_INIT_FREQ_HZ` 设初始频率。

### 2. 正交相干鉴相

```text
z[k] = R_ac[k] * exp(-j*theta_hat[k])
```

实部和虚部分别经过两级一阶低通（`SE_PD_LP_HZ=5 Hz`），然后：

```text
e[k] = atan2(Im(z_lp2), Re(z_lp2))
```

`e[k]` 是相对 NCO 的相位误差，单位 rad。

### 3. 二型 PLL

```text
f_cmd = f_int + Kp*e
f_int += Ki*e*Ts
theta += 2*pi*(f_int + Kp*e)*Ts
```

当前参数：

| 参数 | 值 |
|---|---:|
| `SE_TS_S` | 0.002 s |
| `SE_PD_LP_HZ` | 5 Hz |
| `SE_LOOP_FN_HZ` | 1 Hz |
| `SE_LOOP_ZETA` | 0.8 |
| 对应 `Kp` | 1.6 Hz/rad |
| 对应 `Ki` | 6.28 Hz/(rad·s) |

鉴相器复包络幅值低于 `SE_LOCK_AMP_OHM=0.08 Ω` 时 `valid=0`；连续 250 个
2 ms 拍（500 ms）都低则清捕获/PLL 状态，等待重新捕获。

**显示输出不再跟 `valid` 同步清零。** `SpeedEstimator` 内部新增 `f_out`：
只有幅值足够时才把当前 PLL 频率写入 `f_out`，单拍幅值不足时保持上一次有效值。
粗捕获成功播种时也会先把 `f_out` 置为粗测频率，避免刚锁上就显示 0。
因此短时幅度起伏只会让 `valid=0`，不会让 `PLLrpm` 瞬间归零；只有连续
500 ms 都无有效幅值，`SpeedEstimator_ClearState` 才把 `f_out` 清 0。

### 4. 原始 R 窗口无效时的处理

`RId_BackgroundTask()` 每 2 ms 可能返回无效原始 R（该通道保持 `-1`）。
此时主 ISR 调用 `SpeedEstimator_Skip()`，而不是直接写 `PllSpd=0`：

- 已锁定时按当前积分频率把 NCO 相位外推一拍，避免恢复输入后相位跳变；
- `tick` 照常递增，粗捕获的过零周期仍按真实时间计算；
- 输出 `f_out` 保持，连续丢满 500 ms 才清状态；
- `valid=0` 只表示“本拍没测到幅值”，不影响显示/串口发送的保持值。

### 5. EMF+HF 播种兜底

自动粗捕获完全依赖 `R_ac` 的正向过零周期，要求最近 3 个周期彼此相差不超过
20%。当三次谐波接近或大于基波时，过零间隔会变成 `T/3、T/3、T/3` 或长短交替，
这个条件可能长时间无法满足，PLL 就会停在 `seeded=0`，显示大段为 0；如果三次
谐波明显占优，还可能直接锁到三倍频。

02E 在 `User/main.c` 增加了只用于**播种**的兜底（不参与后续鉴相）：

- `PLL_EMF_SEED_ENABLE=1` 时，PLL 未播种且 `|SpdActL/R| >= 5 rpm`，
  在下一个有效 2 ms 原始 R 窗口用 `SpdAct` 换算出的频率调用
  `SpeedEstimator_SeedRpm()`，把 NCO 放到该频率；
- 播种之后，相位误差、频率积分、`f_out` 和 `valid` 仍全部来自 `R_ac`，
  所以 PLL 之后是否跟得上、是否有效仍由电阻纹波决定；
- `PLL_EMF_SEED_MIN_RPM` 以下不播种，继续交给过零粗捕获；
- 把 `PLL_EMF_SEED_ENABLE` 改为 0 就恢复纯 `R_ac` 过零捕获。

这个兜底解决的是“已经有较准的 EMF 转速，却因为 R_ac 谐波导致 PLL 长时间
不播种”的问题。如果 EMF 本身在极低速也不准，应把 `PLL_EMF_SEED_MIN_RPM`
设到 EMF 可信的最低转速以上，或关闭该兜底。

### 6. 频率到转速

按 2 电刷、3 换向片，每转子转换向事件数：

\[
N_{ev}=\mathrm{lcm}(2,3)=6
\]

若 30 rpm 输出，则转子 278.3 rpm，换向频率：

\[
f_{ripple}=6\times278.3/60=27.83\ \text{Hz}
\]

换算转速：

\[
n_{out}=\frac{60 f_{ripple}}{6\times9.27666}
\]

如果实测电阻纹波确实只有 3 个主周期/转，把 `SE_EVENTS_PER_REV` 改为 3；
否则 PLL 频率看起来正确，但换算出来的 rpm 会差一倍。

## 四、与速度闭环的关系

**PLL 不进入速度闭环。**

- `SpeedLoop.c` 不包含 `SpeedEstimator`/`PllSpd`；`SpdActL/R` 仍由 8 ms 平滑
  后的 EMF 计算；
- 速度 PI 仍只读 `SpdActL/R`，输出 `CurRefL/R`；
- PLL 的 `PllSpdL/R` 只在 `TIM1` 1 ms 中断里更新，供 OLED 和串口使用；
- 这个工程只验证“R 交流分量 -> PLL 能不能测出低速”，不把 PLL 结果并入 EMF
  或速度 PI。

在 `User/main.c` 中，`RId_BackgroundTask()` 每处理完一个新的 2 ms 块就返回 1，
随后依次更新两路：

```text
RIdRawL_mOhm -> ResistanceEstimator -> R_ac -> SpeedEstimator -> PllSpdL
RIdRawR_mOhm -> ResistanceEstimator -> R_ac -> SpeedEstimator -> PllSpdR
```

## 五、显示与串口

速度界面：

```text
Speed Ctrl 02E
RefRPM :L+0000 R+0000
EncRPM :L+0000 R+0000
EMF+HF :L+0000 R+0000
PLLrpm :L+0000 R+0000
R mOhm :L2650 R2820
Err%   :L  -- R  --
K2+10 K3-10 K4:Q
```

- `PLLrpm` 是 PLL 观测转速，单位输出轴 rpm，只作显示；
- `Err%` 仍是 EMF+HF 相对编码器的误差，不是 PLL 误差；
- `R mOhm` 仍是 02D 的 16 ms 平滑 R。

串口示波帧为六列：

```text
[plot,左EMF,左EMF误差%,右EMF,右EMF误差%,左PLL,右PLL]
```

9600 下六列约 36 字节，发送节拍仍为 45 ms，不需要改波特率。

## 六、构建与验证

Keil ARMCC V5.06 update 5：

```text
Program Size: Code=31078 RO-data=3286 RW-data=260 ZI-data=4308
0 Error(s), 0 Warning(s)
```

校验脚本：

```text
python _verify_02e.py
=== 49 PASS / 0 FAIL ===
```

脚本除了检查源文件/镜像结构和“PLL 未进入速度环”，还用 Python 复现了
`ResistanceEstimator + SpeedEstimator` 的逻辑，验证 30 rpm 和 100 rpm 下
都能自动粗捕获并锁定到正确频率，并额外验证：

- 每 37 拍丢 1 拍原始 R 时，锁定后输出不再间歇归零；
- 200 ms 幅值不足（低于锁幅阈值）时，显示保持上次有效转速；
- 原始 R 持续无效满 500 ms 后，输出才真正归零；
- `R_ac` 三次谐波为基波 2 倍时，EMF 播种后 PLL 仍锁定基波，输出 30 rpm；
- 800 ms 幅值不足清状态后，有 EMF 播种时最长连续零输出只有 1 拍。

以上是编译和离线符号/模型验证，尚未在真实电机上做上板测试；实际 R 纹波的
谐波和噪声、中断耗时需要上板确认。

## 七、注意事项

1. **当前只测速度幅值**。单路电阻标量不能保证分辨旋转方向，`PllSpdL/R`
   始终为非负值；倒车测试时显示的是转速大小。若需要方向，需要利用换向
   纹波的模板/事件顺序或其它方向信息。
2. 自动捕获约在 `R_ac` 峰值 >0.2 Ω、连续 3 个周期一致时启动（默认还有
   EMF 播种兜底）；当前环路
   参数更适合约 5~100 rpm 的观测。更低转速需要相应降低 PLL 带宽/增加
   采样，或回到 EMF/编码器。
3. R_ac 幅值低于约 0.08 Ω 时会被判为无效，避免噪声驱动 PLL；该无效只影响
   `valid`，不会在 500 ms 内把显示零掉；如果实际
   纹波幅值明显小于 1 Ω 峰峰值，需要调整 `SE_LOCK_AMP_OHM`、
   `SE_SEED_MIN_PEAK_OHM`。
4. PLL 用 `sinf/cosf/atan2f`，在 1 ms 中断里每 2 ms 更新两路。当前 F103
   编译通过；上板时应观察 `ISRTime` 是否还在 1 ms 以内，必要时把 PLL 放到
   更低优先级的定时任务。
5. PLL 只是观测，速度环仍由 EMF 闭环。若 PLL 不锁定或 R 估计无效，速度环
   仍按 02D 的方式运行，只是 `PLLrpm` 显示 0。

## 八、文件入口

- [Hardware/ResistanceEstimator.c](Hardware/ResistanceEstimator.c)
- [Hardware/ResistanceEstimator.h](Hardware/ResistanceEstimator.h)
- [Hardware/SpeedEstimator.c](Hardware/SpeedEstimator.c)
- [Hardware/SpeedEstimator.h](Hardware/SpeedEstimator.h)
- [Hardware/CurrentLoop.c](Hardware/CurrentLoop.c)：导出 2 ms 原始 R
- [User/main.c](User/main.c)：1 ms 中断里更新 PLL，OLED/串口观测
- [Hardware/Serial.c](Hardware/Serial.c)：六列示波帧
- [_verify_02e.py](_verify_02e.py)：结构 + 数值校验
