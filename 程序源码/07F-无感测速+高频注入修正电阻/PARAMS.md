# 07F-无感测速 + 高频注入修正电阻 参数归档

由 `7E-无感测速` 复制，在纯反电动势速度链上加入 02D 的高频注入 R 在线估计。
仍然不初始化、不读取编码器；速度环仍 50ms，角度/位置/偏航环沿用 7E。

构建结果：`Code=25528 RO=2680 RW=380 ZI=3860`，0 Error 1 Warning
（`Attitude.c` 原有 `Omega01` 告警），hex 79542 B。

---

## 1. 测速链

```
20kHz 电流环 + 500Hz ±360CCR 注入
        │
        ├─ 2ms(40点)平均 U/I
        ├─ RL 最小二乘 → RIdL/RIdR（慢平滑）
        │
        └─ RId_BackgroundTask() 2ms → Ra_mOhm_L/R_estimate
                │
                └─ SpeedObserver_UpdateEMF() + 2ms平均U/I → EmfSpd
                │
                ▼
SpeedObserver_FilterTick()  1ms，一阶低通 τ=8ms（SL_FILT_SHIFT=3）
        │  SpdFiltL/R，Q4（1/16 rpm）
        ▼
SpeedObserver_Update()  50ms，SpdAct = (SpdFilt + 8) >> 4
        │
        ▼
SpeedLoop_Update()  50ms，速度环 PI ──► CurRefL/CurRefR（mA）
```

速度环的实测输入 `SpdActL/R` 只来自反电动势；直立页的速度环、位置环也用同一组值。

注入只在速度页（K2）和直立页（K1）打开；`CurrentLoop_SetEnable(0)` 会自动撤掉注入。
主循环持有 `Ra_mOhm_L_estimate/Ra_mOhm_R_estimate`；TIM1 的 2ms 任务把 R 传给 EMF 函数。

---

## 2. 速度环模块参数

| 宏 | 值 | 含义 |
|---|---|---|
| `SL_TS_MS` | 50 | 速度环节拍 |
| `SL_KP_Q12` | 5000 | Kp=1.2207 mA/rpm |
| `SL_KI_Q12` | 600 | Ki·Ts=0.1465 mA/rpm 每 50ms |
| `SL_OUT_MAX` | `CL_REF_MAX`=1200 | 速度环输出限幅 mA |
| `MAX_SPEED_RPM` | 450 | 目标转速上限 |

测速观测器（SpeedObserver.c）参数：

| 宏 | 值 | 含义 |
|---|---|---|
| `SL_FILT_SHIFT` | 3 | EMF 低通 1/8，τ=8ms |

高频注入 R 估计参数：

| 宏/参数 | 值 | 含义 |
|---|---|---|
| `RID_INJ_CCR` | 360 | 500Hz 方波 ±360CCR |
| `RID_PERIOD_N` | 40 | 2ms = 20kHz/500Hz |
| `RID_TAU_Q10` | 1024 | 电流 RC 逆滤波 100µs |
| `RID_WARM_SAMPLES` | 400 | 进入后约20ms预热 |
| R 慢平滑 | 1/8 每 2ms | τ≈16ms |

反电动势换算常量在 `Motor.h`：

| 宏 | 值 |
|---|---|
| `EMF_RA_MOHM_L` | 2650 mΩ |
| `EMF_RA_MOHM_R` | 2820 mΩ |
| `EMF_CE_UV_PER_RPM_L` | 9648 µV/rpm |
| `EMF_CE_UV_PER_RPM_R` | 9926 µV/rpm |
| `EMF_TE_US_L` | 820 µs |
| `EMF_TE_US_R` | 803 µs |
| `EMF_L_UH_L` | 2173 µH |
| `EMF_L_UH_R` | 2264 µH |
| `EMF_VBUS_MV` | 12600 mV |

---

## 3. PID 参数（沿用 7E/7D）

| 环 | 名称 | 物理值 | Q12 | 单位 |
|---|---|---|---|---|
| 电流环 | Kp | 2.430 V/A | 2844 | CCR/mA |
| 电流环 | Ki·Ts | 2686 s⁻¹ | 157 | CCR/mA 每 50µs |
| 角度环 | akp | 4.883 | 20000 | 陀螺LSB / 角度LSB |
| 角速度环 | rkp | 0.0276 | 113 | mA / 陀螺LSB |
| 角速度环 | rki | 0.000244 | 1 | mA / 陀螺LSB 每 1ms |
| 速度环 | vkp | 8.975 | 36764 | 角度LSB / rpm |
| 速度环 | vki | 0.250 | 1024 | 角度LSB / rpm 每 50ms |
| 位置环 | poskp | 0.488 | 2000 | 角度LSB / mm |
| 位置环 | poskd | 0.366 | 1500 | 角度LSB / mm(ΔE) |
| 偏航环 | tkp/ykp | 0.200 | 819 | mA per 0.1°/s |
| 偏航环 | tki/yki | 0.002 | 8 | mA per 0.1°/s 每 1ms |

并联角度环已删除，`prakp/prakd` 不再存在。

---

## 4. 与 7E 的差异

| 文件 | 差异 |
|---|---|
| `Hardware/ResistanceEstimator.c` | 5个RId函数 + `Add_HFItoCCR`：`InvFilter_CurrentSample`、`RId_ProcessChannel`、`RId_ProcessBlock`、`RId_BackgroundTask(int *Ra_L,int *Ra_R)`、`RId_SetEnable` |
| `Hardware/ResistanceEstimator.h` | RId 宏、状态和接口；`RIdEn`/`RIdPhase` 供20kHz使用 |
| `Hardware/CurrentLoop.c` | 20kHz电流环调用 `InvFilter_CurrentSample` 和 `Add_HFItoCCR`；关闭时撤注入 |
| `Hardware/CurrentLoop.h` | 不再声明 RId 接口 |
| `Hardware/Motor.c/h` | 删除反电动势测速函数；Motor 只做驱动 |
| `Hardware/SpeedObserver.c/h` | 新增：EMF、在线R、2ms/U/I、8ms低通、SpdAct |
| `User/main.c` | 去掉 1ms 瞬时 EMF；增加 TIM1 2ms任务、`Ra_mOhm_L/R_estimate`、SPD/BAL 注入使能、速度页 R 显示 |
| `Hardware/SpeedLoop.c/h` | 只剩PID参数/给定/使能/PI更新；测速接口全部移出 |

其余 PID、限幅、姿态、转向、位置环与 7E 一致。

---

## 5. 无感边界

- 零速时反电动势为 0，速度环没有反馈，起步靠积分；
- 低速段 EMF 噪声/死区大，速度容易抖或爬行；
- Ra 温漂由在线 R 修正；Ce 温漂、MOS 压降仍需靠标定；
- 位置环由 `SpdAct` 累加，偏置会造成缓慢位置漂移；
- `δRa·I/Ce` 的电流瞬态误差会直接叠加到测速上；R 修正只解决 Ra 的慢漂。

这些是无感测速的物理边界，不是代码 bug。
