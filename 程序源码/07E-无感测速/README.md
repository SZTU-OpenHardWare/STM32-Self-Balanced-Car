# 7E-无感测速

> 由 `7D-陀螺仪转向环` 复制，模拟“采购不到编码电机”的极端情况：
> **完全不使用编码器**，速度环的实测转速只来自反电动势估算，并先做 8ms 一阶低通。

直立环、角度环、偏航转向环、位置环、电流环全部沿用 7D；只改测速链路。

---

## 1. 改了什么

| | 7D | 7E |
|---|---|---|
| 速度反馈 | 编码器 + 反电动势互补融合 | **纯反电动势** |
| 编码器 | `Encoder_Init` / `Encoder_Get` | **不初始化、不读取** |
| `Encoder.c/h` | 编译进工程 | **已从工程和目录删除** |
| 速度反馈更新 | 50ms 编码器窗口 + 1ms EMF 融合 | 1ms EMF → 8ms 低通 → 50ms 速度环 |
| 速度环调用 | `SpeedLoop_Update(EncL, EncR)` | `SpeedLoop_Update()` |
| 50ms 节拍 | `EncDiv` | `SlowDiv`（只做慢任务分频） |

7E 的 `Hardware/SpeedLoop.c` 只保留：

```c
EmfSpdL/R           // GetSpeed_FromEMF() 每 1ms 更新
    │ τ=8ms 一阶低通（1ms 调用）
    ▼
SpdFiltL/R（Q4）    // 1/16 rpm
    │ 50ms 四舍五入
    ▼
SpdActL/R（rpm）    // 速度环 PI 的实测输入
```

`speed loop PI` 仍用原来的 `Kp=5000/4096≈1.22mA/rpm`、`Ki·Ts=600/4096≈0.146`。

---

## 2. 反电动势测速原理

```
U = I·Ra + Ce·n
n = (U − I·Ra) / Ce
```

- `U` 由当前 CCR 和母线电压 12.6V 折算；
- `Ra`、`Ce` 用 `Motor.h` 里左右轮各自的实测值；
- `GetSpeed_FromEMF()` 每 1ms 用本拍电流和当前占空比算一次，结果写 `EmfSpdL/R`；
- 1ms 估算噪声较大，所以再用 τ=8ms 一阶低通得到 `SpdFilt`。

---

## 3. 无感的物理边界（必须接受）

1. **零速没有反馈**：反电动势与转速成正比，0rpm 时输出为 0。速度环起步只能靠积分把电流推上去，车动了以后 EMF 才建立，所以起步会比编码器方案软。
2. **低速噪声/死区**：几 rpm 到几十 rpm 时，EMF 估算误差和噪声占比很大，速度环会抖或爬行。
3. **慢偏置无法自消**：Ra、Ce 标定误差、MOS 压降、温漂都是转速偏置。编码器方案可以用编码器做绝对基准自动修掉，7E 没有这个基准。
4. **位置环会漂**：`PosErr` 由 `SpdAct` 累加，EMF 偏置会变成位置误差的缓慢漂移；这是无感方案的结构性问题，不是调参能完全解决的。
5. **电流瞬态误差**：`δRa·I/Ce` 会直接叠在转速上，电流越大误差越大。

因此 7E 适合验证“没有编码器能不能跑”，不适合要求低速平稳、长时间位置保持的场合。

---

## 4. 上板建议

1. 先确认 `Ra`、`Ce` 是两轮各自实测值（`Motor.h` 的 `EMF_RA_MOHM_L/R`、`EMF_CE_UV_PER_RPM_L/R`）；
2. 速度页先给低速目标（例如 50~100rpm），观察 `SpdAct` 是否跟得上、是否爬行；
3. 若起步困难：先加大速度环 `Ki`（`SL_KI_Q12`），不要先加 `Kp`；
4. 若稳态抖动：把 `Kp` 稍降，或把 8ms 低通加大到 12~16ms；
5. 直立页的速度/位置环也吃同一套 EMF 速度，位置漂移属正常现象。

---

## 5. 构建

```
Code=23432  RO=2680  RW=304  ZI=3216
0 Error  1 Warning（Attitude.c 原有 Omega01）
hex 73626 B
```

工程里已没有 `Encoder.c/h`，`Project.uvprojx` 也移除了这两个文件项。

---

## 6. 与 7D 的差异汇总

| 文件 | 差异 |
|---|---|
| `Hardware/SpeedLoop.c` | 删除互补融合、编码器换算、偏置积分；改为 EMF 8ms 低通 + 50ms 速度环 |
| `Hardware/SpeedLoop.h` | `SpeedLoop_Update(void)` 无参；删除编码器相关宏/接口 |
| `User/main.c` | 删除 `Encoder_Init`、`Encoder_Get`、`EncL/EncR`；`EncDiv→SlowDiv`；EMF 先算再滤波 |
| `Hardware/Encoder.c/h` | **删除**，并从 Keil 工程移除 |
| `Project.uvprojx` | 移除 Encoder.c/h 文件项 |

其余 PID、限幅、姿态、转向、位置环与 7D 一致。
