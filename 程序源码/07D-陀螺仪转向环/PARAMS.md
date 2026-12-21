# 07D 参数归档（陀螺仪转向环，初版）

由 `07C-互补滤波测速` 复制，**只改转向环**。直立回路参数与 07C 定稿逐字相同，
转向环的量纲从 `mA/rpm` 换成 `mA/(0.1°/s)`，因此 `tkp/tki` 的数值**不能沿用 07C**。

构建结果：`Code=25244  RO=2680  RW=324  ZI=3220`，0 Error 1 Warning，
hex 78732 B。警告是 `Attitude.c` 里历史遗留的 `Omega01`（07C 即有）。

> 状态：转向对象（轮距、绕 Z 惯量）未实测，`tkp/tki` 是保守初值，
> 实车整定后请在本表末尾追加定稿值，不要覆盖本版。

---

## 1. 环路时序

| 环 | 周期 | 输入 → 输出 | 输出限幅 |
|---|---|---|---|
| 电流环（左右各一） | 20 kHz | CurRef(mA) → CCR | ±3600 CCR |
| 角速度环 PI | 1 ms | ωref − ω（陀螺LSB）→ 共模电流 mA | ±1200 mA |
| 滞后校正 | 1 ms | 电流 mA → 电流 mA | 不单独限幅 |
| 超前校正 | 1 ms | 电流 mA → 电流 mA | 不单独限幅 |
| 角度环 P | 1 ms | θref − θ（角度LSB）→ ωref | ±10286 陀螺LSB（±90°/s） |
| 倾角指令低通 | 1 ms | SpdCmdRaw → θref | 一阶，τ=16ms |
| 速度环 PI | 50 ms | SpdRef − SpdAct（rpm）→ θref | ±1820 角度LSB（±10°） |
| 位置环 PD | 50 ms | PosErr(mm) → θref | ±1820 角度LSB（±10°） |
| **转向环 PI（偏航）** | **1 ms** | **YawRef − YawAct（0.1°/s）→ ΔI** | **±600 mA** |

速度环与位置环相加后钳到 ±1820，再经低通成 θref。
转向环与直立环并联，合成后单轮再钳到 `CL_REF_MAX = 1200mA`。

---

## 2. PID 参数

Q12 = Q1000 × 4096 / 1000（截断）。物理值一栏是 OLED/蓝牙看到的数。

| 环 | 名称 | 物理值 | Q12 | 单位 | 说明 |
|---|---|---|---|---|---|
| 电流环 | Kp | 2.430 V/A | 2844 | CCR/mA | 07 定稿，未改 |
| 电流环 | Ki·Ts | 2686 s⁻¹ | 157 | CCR/mA 每 50µs | 07 定稿，未改 |
| 角度环 | akp | 4.883 | 20000 | 陀螺LSB / 角度LSB | 07 定稿，未改 |
| 角速度环 | rkp | 0.0276 | 113 | mA / 陀螺LSB | 07 定稿，未改 |
| 角速度环 | rki | 0.000244 | 1 | mA / 陀螺LSB 每 1ms | 07 定稿，未改 |
| 角速度环 | rkd | 0 | 0 | 同上 | 未启用 |
| 速度环 | vkp | 8.975 | 36764 | 角度LSB / rpm | 07 定稿，未改 |
| 速度环 | vki | 0.250 | 1024 | 角度LSB / rpm 每 50ms | 07 定稿，未改 |
| 位置环 | poskp | 0.488 | 2000 | 角度LSB / mm | 07 定稿，未改 |
| 位置环 | poskd | 0.366 | 1500 | 角度LSB / mm(ΔE) | 07 定稿，未改 |
| 转向环 | **tkp / ykp** | **0.200** | **819** | **mA per 0.1°/s** | **07D 初值**，满杆误差 1200 → 240mA |
| 转向环 | **tki / yki** | **0.002** | **8** | **mA per 0.1°/s 每 1ms** | **07D 初值**，Ti=100ms |

转向环 PID 初始化（`User/main.c`）：

```c
MyPID_Init(&PidYaw, 819, 8, 0, BAL_YAW_CUR_MAX, 12);
```

`MyPID_Compute` 的 D 字段不参与（KdQ=0），转向环只有 P/I。

---

## 3. 偏航相关常量

| 宏 / 变量 | 值 | 含义 |
|---|---|---|
| `BAL_YAW_SIGN` | −1 | GZ 原始符号翻成"右转为正" |
| `BAL_YAW_LSB_NUM / DEN` | 7 / 80 | 1 陀螺LSB = 8.75mdps = 0.0875 个 0.1°/s |
| `BAL_YAW_SPD_MAX` | 1200 | 满杆目标 ±120.0°/s（0.1°/s 单位） |
| `BAL_YAW_CUR_MAX` | 600 | 差动电流限幅 ±600mA |
| `ATT_GYRO_YAW_AXIS` | 2 | 偏航陀螺轴 Z |
| `Att_YawRaw` | ±32767 | GZ 减零偏，陀螺LSB，右转为负 |
| `Att_OffsetYaw` | ±32767 | 偏航陀螺零偏，`Att_StartCalib` 采 1000 点 |
| `BalYawRef / BalYawAct` | ±2867 | 目标/实测偏航角速度，0.1°/s |
| `BalYawCmd` | ±600 | 差动电流 ΔI，mA |

**示波帧**：
`[plot,俯仰角×100, YawRef, YawAct, BalCurCmd, BalYawCmd, CurActL]`，
偏航两列是 0.1°/s 定点数：60% 摇杆的 720 表示 72.0°/s，满杆 1200 表示 120.0°/s。

换算：

```
YawAct = BAL_YAW_SIGN × Att_YawRaw × 7 / 80     （整数，四舍五入）
满量程：raw ±32767 → ∓2867（∓286.7°/s）
最大量化误差：0.5 个内部单位 = 0.05°/s
```

目标映射（`Serial.c`）：

```
YawRef = RH × BAL_YAW_SPD_MAX / 100      RH ∈ [−100,+100]
```

---

## 4. 上电核对

### 4.1 零偏校准（必须，两步）

进姿态页 K2 后按 K1 两次：第一次只校陀螺（含偏航 GZ），第二次只校加速度计。

1. 车体**静止、不绕竖直轴转动**即可，姿态随意，按 K1，等 `CAL-G 1000/1000`；
2. 把车摆成物理直立（与机械中值一致），再按 K1，等 `CAL-A 1000/1000`。

直立页静止时 `Yaw` 应稳定在 ±0.2°/s 内。两步各写各的零偏，互不清零；
两步都做完后进度回到第一步，再按 K1 又从陀螺开始（要中止按 K4 返回主界面）。

### 4.2 蓝牙回读

```
[pid,akp,4883]   [pid,rkp,28]   [pid,rki,1]
[pid,vkp,8975]  [pid,vki,250]
[pid,tkp,200]   [pid,tki,2]
[pid,poskp,488] [pid,poskd,366]
[pid,rkd,0]
```

`tki=2` 的 Q12 = 8，与代码一致；但若发 `tki=1` 会得到 Q12 4（Ti 翻倍），
再发 2 才回到 8。转向环两个小系数建议直接改 `main.c`，不要用蓝牙反复试探。

---

## 5. 与 07C 的差异汇总

| 文件 | 差异 |
|---|---|
| `Hardware/Attitude.h` | 新增 `ATT_GYRO_YAW_AXIS`、`Att_YawRaw`、`Att_OffsetYaw` |
| `Hardware/Attitude.c` | `Att_StartCalib` 多累加 GZ；`Att_Update` 每拍算 `Att_YawRaw` |
| `Hardware/Balance.h` | 偏航常量、`YawRate_FromGyro` / `YawLoop_Update`；`PidTurn→PidYaw` |
| `Hardware/Balance.c` | 新增换算与 1ms 偏航 PI；删除 50ms 差速转向 |
| `Hardware/Serial.h/.c` | 右摇杆映射改为 ±120.0°/s；`TurnRef→YawRef` |
| `User/main.c` | 1ms 偏航环、OLED °/s、示波六列、`PidYaw` 初值 819/8 |
| `README.md` / `PARAMS.md` / `_verify_yaw.py` | 本版文档与核对脚本 |

其余参数、限幅、位置环、轮速修正、校正级、电流环均与 07C 相同。

---

## 6. 版本沿革

| 版本 | 关键变化 |
|---|---|
| 07C 定稿 | 直立/速度/位置环、超前+滞后、转向环 50ms 差速 PI（tkp 0.610、tki 0.488） |
| **07D 初版** | 转向反馈改 GZ 偏航角速度（0.1°/s，右转为正）；转向环 50ms→**1ms**；tkp/tki 按新量纲重填 **0.200/0.002**；GZ 纳入零偏校准 |
| 12-14 校准拆两步（06 及以后全部项目） | `Att_StartCalib(Kind)` 分 `ATT_CAL_GYRO` / `ATT_CAL_ACC`；姿态页 K1 第一次校陀螺、第二次校加速度计；屏上 `K1:CAL-G` / `K1:CAL-A`、进度 `CAL-G` / `CAL-A`。陀螺步只写 `Att_Offset[2]`（07D/7E 连 `Att_OffsetYaw`），加速度计步只写 `Att_Offset[0]/[1]` |
