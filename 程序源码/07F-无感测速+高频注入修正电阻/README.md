# 07F-无感测速 + 高频注入修正电阻

从 `7E-无感测速` 复制，在**完全不使用编码器**的速度链上加入 02D 的高频注入 R 在线估计：

- 7E 原有测速链：`EMF → τ=8ms 低通 → 50ms 速度环`；
- 本工程在 EMF 公式中用在线 R：
  ```text
  n = (U_avg − I_avg·R_online) / Ce
  ```
- 高频注入只在速度页（K2）和直立页（K1）打开；当前页、姿态页、校准页关闭；
- 冷态 R、L、Ce 参数完全沿用 02D；
- 速度页会显示左右在线 R 估计。

## 一、和 7E 的区别

| | 7E | 07F |
|---|---|---|
| 速度反馈 | EMF，冷态固定 Ra | **EMF，R 由 500Hz 注入在线修正** |
| 注入 | 无 | **500Hz ±360CCR，2ms 一个周期** |
| EMF 输入 | 1ms 瞬时电流/CCR | **2ms 同步平均 U/I（扣掉注入）** |
| R 更新 | 无 | 40点 RL 最小二乘，2ms 一拍，慢平滑 |
| 速度环 | 50ms，Kp=5000，Ki=600 | **保持不变** |
| 编码器 | 无 | **仍然无** |

注意：本工程保持 7E 的 **50ms 速度环节拍和 5000/600 整定**，没有搬 02D 的 10ms 速度环。

## 二、数据通路

```text
20kHz 电流环 + 500Hz ±360CCR 注入
        │
        ├─ 上一拍实际总CCR + 本拍电流
        ├─ 中心差分 100µs RC 逆滤波
        ├─ 40点(2ms)同步平均 → RL最小二乘 → RIdL/RIdR
        │
        └─ 2ms平均U/I + 在线R → SpeedObserver_UpdateEMF()
                                      │
                                      └─ EmfSpd（2ms更新）
                                              │
                                  SpeedObserver_FilterTick() 1ms，8ms低通
                                              │
                                  SpeedObserver_Update() 50ms → SpdAct
                                              │
                                      SpeedLoop_Update() 50ms PI
```

关键点：

1. **500Hz 注入与 2ms 窗口严格同步**；U/I 取同一个 2ms 窗的平均。
2. **R 在线修正**：R 无效（-1）时退回到 `EMF_RA_MOHM_L/R` 冷态宏。
3. **1ms 分支不再做瞬时EMF**；TIM1 的 2ms 任务先调用
   `RId_BackgroundTask(&Ra_mOhm_L_estimate, &Ra_mOhm_R_estimate)` 算出 R，
   再用这个 R 和 2ms 平均 U/I 调用 `SpeedObserver_UpdateEMF()`。
4. 速度页和直立页进入时 `RId_SetEnable(1)`；`CurrentLoop_SetEnable(0)` 会自动撤掉注入。

## 三、冷态参数（沿用 02D）

`Hardware/Motor.h`：

| 宏 | 左 | 右 |
|---|---:|---:|
| `EMF_RA_MOHM_L/R` | 2650 mΩ | 2820 mΩ |
| `EMF_CE_UV_PER_RPM_L/R` | 9648 µV/rpm | 9926 µV/rpm |
| `EMF_TE_US_L/R` | 820 µs | 803 µs |
| `EMF_L_UH_L/R` | 2173 µH | 2264 µH |
| `EMF_VBUS_MV` | 12600 mV | 12600 mV |

R 估计：

- `RID_INJ_CCR = 360`；
- `RID_PERIOD_N = 40`（20kHz/500Hz=2ms）；
- `RID_TAU_Q10 = 1024`（100µs RC 逆滤波）；
- `RID_WARM_SAMPLES = 400`（约20ms预热）；
- 2ms 窗 LS 后 R 再按 1/8 慢平滑（每拍2ms，τ≈16ms）。

## 四、速度页显示

```text
Speed Ctrl
RefRPM :L+0000 R+0000
ActRPM :L+0000 R+0000
L+0000mA R+0000mA
L00.00V R00.00V
R mOhm:L2650 R2820
K2:+10 K3:-10
K4:Quit
```

- `ActRPM` 是 EMF+在线 R 后的速度，再经 8ms 低通；
- `R mOhm` 是在线 R 估计，`-1` 表示尚未出结果/未开启注入；
- 没有编码器，因此没有编码器对照列。

## 五、构建与验证

```text
Code=25528  RO=2680  RW=380  ZI=3860
hex 79542 B
0 Error(s), 1 Warning（Attitude.c 原有 Omega01）
```

验证脚本：

```text
python _verify_07f.py   # 50 PASS / 0 FAIL
python _verify_rid.py   # 07F R模型，250Hz电流环增益
```

`_verify_rid.py` 使用 7E 的电流环增益 `Kp_Q12=2844 / Ki_Q12=157`，模型结果：

```text
R估计  2633 / 2800 mΩ
真值   2650 / 2820 mΩ
误差   -0.64% / -0.71%
Ipp    458 / 439 mA
```

## 六、仍需注意

1. **Ce 仍是冷态标定值**。在线 R 只修铜温漂；磁钢 Ce 温漂、MOS 压降等慢偏置仍在。
2. 7E 是无感方案，低速仍受 EMF 信噪比限制；本工程不会改变这一点。  
   低速/零速的改善是 02D 的 R 修正，不是 PMSM 的凸极高频位置估计。
3. 7E 速度环仍是 50ms、Kp=5000、Ki=600；如果要在低速加大 Ki 或改速度环，重新整定后再上板。
4. 注入会带来 500Hz 电流纹波和轻微噪声。注入只在速度/直立页打开，离开自动关闭。
5. 7E 的位置环由 `SpdAct` 累加，EMF 偏置仍可能造成位置漂移；R 修正只减小 Ra 温漂这一项。
6. 7E 原工程没有 `Encoder.c/h`，本工程仍然没有编码器。

## 七、ResistanceEstimator 模块

高频注入和 R 估计已从 `CurrentLoop.c` 拆到独立模块：

```text
Hardware/ResistanceEstimator.c
Hardware/ResistanceEstimator.h
```

其中包含：

| 函数 | 说明 |
|---|---|
| `InvFilter_CurrentSample()` | 原 `RId_Sample()`，20kHz 中做 100µs RC 逆滤波并填 40 点缓冲 |
| `RId_ProcessChannel()` | 单路 RL 最小二乘和 R 慢平滑 |
| `RId_ProcessBlock()` | 2ms 双路求和、均值、调用通道处理 |
| `RId_BackgroundTask(int *Ra_L, int *Ra_R)` | 2ms 后台取出满窗，并把左右 R 通过指针交给主循环 |
| `RId_SetEnable()` | 注入使能/复位 |
| `Add_HFItoCCR()` | 按相位把 ±HFI_amp 叠加到两路原始 CCR 并限幅 |

`Add_HFItoCCR` 的接口为：

```c
void Add_HFItoCCR(int16_t HFI_amp, uint8_t HFIPhase,
                  volatile int16_t *CCR_OriginalL,
                  volatile int16_t *CCR_OriginalR);
```

当前循环的中断只保留调用：

```c
if (RIdEn)
    InvFilter_CurrentSample(CurActL, CurActR, CurDutyL, CurDutyR);

CurrentLoop_Update(...);

if (RIdEn)
{
    Add_HFItoCCR(RID_INJ_CCR, RIdPhase, &CurDutyL, &CurDutyR);
    RIdPhase++;
    if (RIdPhase >= RID_PERIOD_N) RIdPhase = 0;
}
```

主循环保存在线 R：

```c
int Ra_mOhm_L_estimate = EMF_RA_MOHM_L;
int Ra_mOhm_R_estimate = EMF_RA_MOHM_R;
```

TIM1 的 2ms 任务里：

```c
if (RIdEn)
{
    RId_BackgroundTask(&Ra_mOhm_L_estimate, &Ra_mOhm_R_estimate);
    SpeedObserver_UpdateEMF(RIdMeanUL_mV, RIdMeanIL_mA, Ra_mOhm_L_estimate,
                            RIdMeanUR_mV, RIdMeanIR_mA, Ra_mOhm_R_estimate);
}
```

`RId_BackgroundTask` 只负责估计和写出 R；`SpeedObserver_UpdateEMF()` 由主循环显式传 R、平均 U/I。速度页显示的也是 `Ra_mOhm_L/R_estimate`。

## 八、SpeedObserver 模块

测速全部集中在 `Hardware/SpeedObserver.c/.h`：

| 函数 | 节拍 | 说明 |
|---|---|---|
| `SpeedObserver_Init()` | 初始化 | 清 EmfSpd/SpdFilt/SpdAct |
| `SpeedObserver_Anchor()` | 进入速度/直立页 | 把平滑器和 SpdAct 锚到当前 EmfSpd |
| `SpeedObserver_UpdateEMF()` | 2ms | 用平均U/I和在线R算 EMF，写入内部 EmfSpd |
| `SpeedObserver_FilterTick()` | 1ms | EmfSpd → τ=8ms 低通 SpdFilt |
| `SpeedObserver_Update()` | 50ms | SpdFilt(Q4) → SpdAct(rpm) |

`SpeedLoop.c/.h` 只剩：

- `SL_KP_Q12`、`SL_KI_Q12`、`SL_OUT_MAX`、`SL_TS_MS` 等 PID/节拍参数；
- `SpdRefL/R`、`SpdLoopEn`；
- `SpeedLoop_Init()`、`SpeedLoop_SetEnable()`、`SpeedLoop_Update()`。

速度环不再声明 `SpdAct`、`SpdFilt`、`EmfSpd`，也不再有 `SpeedLoop_FilterTick()`。

## 九、文件入口

- [Hardware/CurrentLoop.c](Hardware/CurrentLoop.c)：20kHz电流环、调用 HFI 和电阻采样/后台
- [Hardware/ResistanceEstimator.c](Hardware/ResistanceEstimator.c)：RId 的5个函数 + `Add_HFItoCCR`
- [Hardware/ResistanceEstimator.h](Hardware/ResistanceEstimator.h)：RId 宏、状态和接口
- [Hardware/SpeedObserver.c](Hardware/SpeedObserver.c)：EMF、在线R、8ms低通、SpdAct
- [Hardware/SpeedObserver.h](Hardware/SpeedObserver.h)：测速观测器接口
- [Hardware/SpeedLoop.c](Hardware/SpeedLoop.c)：只剩速度环PID和PI更新
- [User/main.c](User/main.c)：SPD/BAL 注入使能、TIM1 2ms任务、Ra变量、速度页 R 显示
- [Hardware/Motor.h](Hardware/Motor.h)：冷态 R/L/Ce
- [_verify_07f.py](_verify_07f.py)：结构与迁移校验
- [_verify_rid.py](_verify_rid.py)：R 估计平均模型
