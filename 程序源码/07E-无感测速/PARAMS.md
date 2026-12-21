# 7E-无感测速 参数归档

由 `7D-陀螺仪转向环` 复制，**只把测速链路换成纯反电动势**：
不初始化、不读取编码器，`Encoder.c/h` 已从工程和目录删除。
直立/角度/偏航转向/位置/电流环参数沿用 7D。

构建结果：`Code=23432 RO=2680 RW=304 ZI=3216`，0 Error 1 Warning
（`Attitude.c` 原有 `Omega01` 告警），hex 73626 B。

---

## 1. 测速链

```
GetSpeed_FromEMF()  1ms，用 CurInst 和当前 CCR 算 EmfSpdL/R
        │
        ▼
SpeedLoop_FilterTick()  1ms，一阶低通 τ=8ms（SL_FILT_SHIFT=3）
        │  SpdFiltL/R，Q4（1/16 rpm）
        ▼
SpeedLoop_Update()  50ms，SpdAct = (SpdFilt + 8) >> 4
        │
        ▼
速度环 PI ──► CurRefL/CurRefR（mA）
```

速度环的实测输入 `SpdActL/R` 只来自反电动势；直立页的速度环、位置环也用同一组值。

---

## 2. 速度环模块参数

| 宏 | 值 | 含义 |
|---|---|---|
| `SL_TS_MS` | 50 | 速度环节拍 |
| `SL_KP_Q12` | 5000 | Kp=1.2207 mA/rpm |
| `SL_KI_Q12` | 600 | Ki·Ts=0.1465 mA/rpm 每 50ms |
| `SL_FILT_SHIFT` | 3 | EMF 低通 1/8，τ=8ms |
| `SL_OUT_MAX` | `CL_REF_MAX`=1200 | 速度环输出限幅 mA |
| `MAX_SPEED_RPM` | 450 | 目标转速上限 |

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

## 3. PID 参数（沿用 7D）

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

## 4. 与 7D 的差异

| 文件 | 差异 |
|---|---|
| `Hardware/SpeedLoop.c` | 删除编码器/EMF 互补融合、`SpdBias`、`SpdRem`、`SL_FUSE_*`、`SL_ENC_TO_RPM_Q12`、`SpeedRPM_Update`；只保留 EMF 8ms 低通 + 50ms 速度 PI |
| `Hardware/SpeedLoop.h` | `SpeedLoop_Update(void)` 无参；删除编码器接口 |
| `User/main.c` | 删除 `Encoder_Init`、`Encoder_Get`、`EncL/EncR`；`EncDiv→SlowDiv`；先算 EMF 再低通 |
| `Hardware/Encoder.c/h` | 删除，并从 `Project.uvprojx` 移除 |

其余 PID、限幅、姿态、转向、位置环与 7D 一致。

---

## 5. 无感边界

- 零速时反电动势为 0，速度环没有反馈，起步靠积分；
- 低速段 EMF 噪声/死区大，速度容易抖或爬行；
- Ra/Ce 偏置、MOS 压降、温漂无法用编码器基准修正；
- 位置环由 `SpdAct` 累加，偏置会造成缓慢位置漂移；
- `δRa·I/Ce` 的电流瞬态误差会直接叠加到测速上。

这些是无感测速的物理边界，不是代码 bug。
