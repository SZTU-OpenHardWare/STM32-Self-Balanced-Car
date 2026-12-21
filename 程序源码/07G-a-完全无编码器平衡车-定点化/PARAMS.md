# 07G-a-完全无编码器平衡车 参数归档（TIM1 定点化）

由 `07F-无感测速+高频注入修正电阻` 复制，控制结构沿用 07F；测速链换成
`02G-完全无编码器测速` 的 02G 两段式架构。TIM1 保持 1ms（1kHz），
PID/递归滤波参数为原 1ms 版本。仍然不初始化、不读取编码器。

本版由 07G 复制，TIM1 可达路径改成定点；构建结果：
`Code=29768 RO=5088 RW=412 ZI=7196`，0 Error / 0 Warning。

---

## 1. 测速链

```text
20kHz 电流环
  ├─ MyEMFCalculator_Sample()：RC逆滤波、E=U-I·R-L·di/dt、4点平均
  │     └─ MyPLL_Sample()（5kHz）
  ├─ ResistanceEstimator_Sample()：40点/2ms 窗口
  ├─ 电流环 PI
  └─ MyHFI_AddToDuty(HfiEnL,HfiEnR)：按轮 500Hz ±360CCR 注入

TIM1 1ms（1kHz）
  ├─ SpeedEstimator_Tick1ms()：HF+EMF 低速输出一阶平滑（每1ms）
  ├─ 每1ms调用：ResistanceEstimator_BackgroundTask()（每2ms窗更新平均 U/I、在线 R）
  ├─ 每1ms调用：SpeedEstimator_UpdateOneWheel()（速度页/直立页）
  │     └─ 左右轮交替，每拍只更新一轮；在线R算EmfSpd，PllRun时再用宏R
  │        算粗估并跑该轮PLL；单轮仍2ms，每拍最多2次CalcRpm
  ├─ 每10ms：SpeedEstimator_Update10ms()：两段式切换
  └─ 每50ms：SpeedLoop_Update()
        ├─ SpdAct = SenSpd
        └─ 速度页 PI / Balance 速度与位置环
```

### 1.1 TIM1 1ms 与原始节拍

| 项目 | 1ms 设置 |
|---|---|
| TIM1 | `ARR=999`，1ms（1kHz） |
| 2ms 任务 | 电阻后台每次 1ms 调用、按 2ms 窗返回；测速每 1ms 只更新单侧轮，左右交替，单轮 2ms |
| 10ms / 50ms | `SpdDiv>=10` / `SlowDiv>=50` |
| 速度指令限速 | 加速 100rpm/s（50ms 一拍 5rpm），减速不限；反向先回 0 再限速加速 |
| 速度/转向环积分 | `PidRate.KiQ=1`、`PidYaw.KiQ=8`；`Balance_SetGain` 直接写 Q12 |
| 姿态解算 | `ATT_DT_US=1000`；LPF α=85/256；陀螺增量 NUM=15929；互补权重 30；窗口 50 点；校准 1000 点 |
| 直立环滤波 | 俯仰指令低通 `BAL_LP_SHIFT=4`；超前 A=15/OMB=30；滞后 A=16/OMB=32 |
| 速度反馈滤波 | `SPD_FILT_SHIFT=3`，τ≈7ms |
| 其他节拍 | Key 20ms（Count>=20）；摇杆 100ms（+1）；指令超时按1ms递减；电流平均 100 点=100ms |

两段式：

- `SenMode=0`：HF+EMF，低速段用在线 R；
- `SenMode=1`：EMF+PLL，高速段；
- HF+EMF 段用 HF+EMF 轮速判断，`>220rpm` 进 PLL；
  PLL 段用 PLL 轮速判断，`<200rpm` 回 HF+EMF，连续 5 拍确认，两轮独立；
- 进入 PLL 额外要求 `MyPLL_IsValid()` 有效且 `PllSpd>=200rpm`；
  PLL 失锁/幅值无效时 `SenSpd` 立即回退到 HF+EMF 输出，模式确认 5 拍后回 HF；
- PLL 模式下对应轮 `HfiEn=0`，HF+EMF 轮保留注入。

## 2. 保留的 07F 控制参数

| 环 | 参数 | 值 |
|---|---|---|
| 电流环 | Kp / Ki·Ts | 2844 / 157（Q12，50µs） |
| 电流环 | 输出限幅 | ±3600 CCR |
| 速度环（速度页） | 节拍 | 50ms |
| 速度环（速度页） | Kp / Ki·Ts | 5000 / 600（Q12，50ms） |
| 速度环（直立页） | vkp / vki | 36764 / 1024（Q12） |
| 位置环 | poskp / poskd | 2000 / 1500（Q12） |
| 速度指令限速 | 加速/减速 | 加速 100rpm/s；减速不限 |
| 角度环 | akp | 20000（Q12） |
| 角速度环 | rkp / rki | 113 / 1（Q12） |
| 转向环 | tkp / tki | 819 / 8（Q12） |
| 目标速度上限 | `MAX_SPEED_RPM` | 450 rpm |

## 3. 02G 测速参数

### 3.1 EMF 估算

| 宏 | 值 | 说明 |
|---|---:|---|
| `EMF_RC_A_Q8` | 155 | 100µs RC 逆滤波的 a，Q8 |
| `EMF_RC_INV_Q8` | 651 | 逆滤波系数，Q8 |
| `EMF_PLL_L_COMP` | 1 | 1=减 L·di/dt；0=只用 U-I·R |

### 3.2 PLL（07G-a 定点）

| 宏 | 值 | 说明 |
|---|---:|---|
| `EP_FREQ_Q4_MIN/MAX` | 160 / 22400 | 10Hz / 1400Hz，Q4 Hz |
| `EP_FREQ_Q4_PER_RPM_Q8` | 3800 | rpm → Q4 Hz，Q8 系数 |
| `EP_RPM_Q16_PER_FREQ_Q4` | 4415 | Q4 Hz → rpm，Q16 系数 |
| `EP_PHASE_WORD_PER_Q4` | 53687 | 1Q4 Hz 对应 NCO 相位增量 |
| `EP_PLL_PD_ALPHA_Q12` | 704 | I/Q 两级低通（150Hz、5kHz） |
| `EP_PLL_KP_MUL/SHIFT` | 5 / 5 | kp=40Hz/rad 的定点乘移 |
| `EP_PLL_KI_MUL/SHIFT` | 1005 / 15 | ki·Ts=7.85398Hz/(rad·s) 的定点乘移 |
| `EP_EMF_HPF_Q4` | 2400 | 未播种固定的高/低通粗估频率=150Hz |
| `EP_EMF_HPF_RATIO/LPF_RATIO` | 4/5、3/2 | 高通0.8×、低通1.5×粗估 |
| `EP_SEED_MIN_RPM` | 60 rpm | 粗估转速达到此值才给 PLL 播种 |
| `EP_LOCK_AMP2` | 100 | (10mV)^2，I/Q 有效幅值门限 |
| `EP_COARSE_GUARD_LO/HI_PCT` | 75 / 135 | 粗估频率一致性窗口 0.75/1.35 |
| `EP_COARSE_GUARD_TICKS` | 5 | 连续 5 个 2ms 拍越界后重播种 |

### 3.3 两段式切换

| 宏 | 值 | 说明 |
|---|---:|---|
| `SEN_SWITCH_RPM` | 220 rpm | HF+EMF 轮 >220rpm 进 PLL |
| `SEN_SWITCH_HYST_RPM` | 20 rpm | PLL 轮 <200rpm 回 HF+EMF |
| `SEN_SWITCH_CONFIRM_TICKS` | 5 | 5 个 10ms 拍确认 |
| `PLL_RUN_RPM` | 120 rpm | HF+EMF 轮达到此速度才重新启动 20kHz EMF/PLL 预计算 |
| `PLL_RUN_HYST_RPM` | 20 rpm | 门控迟滞：120rpm 启动，降到 100rpm 才停 |

### 3.3.1 07G 相对 02G 的中断负载修正

| 项目 | 02G | 07G |
|---|---|---|
| HF+EMF 一阶滤波 | `SPD_FILT_SHIFT=5`，τ=32ms | **`SPD_FILT_SHIFT=3`，τ≈7ms（1ms 拍）** |
| 2ms 鉴相 | `atan2f` 软浮点 | **12 级整数 CORDIC（Q12 rad），精度约 0.05°** |
| HPF/LPF 截止系数 | 每 2ms 调 4 次 `expf` | **查 2Hz 步长 Q15 表（`MyPLL_AlphaTable.h`），运行时无 expf** |
| 20kHz 瞬时 EMF | HF+EMF 轮也一直算 | **HF+EMF 轮 <120rpm 时跳过，≥120rpm 预启动** |

### 3.4 R 估计与注入

| 宏/参数 | 值 | 说明 |
|---|---:|---|
| `HFI_INJ_CCR` | 360 | 500Hz ±360CCR |
| `HFI_PERIOD_N` | 40 | 2ms = 20kHz/500Hz |
| `RID_WARM_SAMPLES` | 400 | 进入后约 20ms 预热 |
| `RID_TAU_Q10` | 1024 | 电流 RC 逆滤波 100µs |
| R 慢平滑 | 1/8 每 2ms | τ≈16ms |

### 3.5 电机冷态参数（Motor.h）

| 宏 | 左 | 右 |
|---|---:|---:|
| `EMF_RA_MOHM_L/R` | 2650 mΩ | 2820 mΩ |
| `EMF_CE_UV_PER_RPM_L/R` | 9648 µV/rpm | 9926 µV/rpm |
| `EMF_TE_US_L/R` | 820 µs | 803 µs |
| `EMF_L_UH_L/R` | 2173 µH | 2264 µH |
| `EMF_VBUS_MV` | 12600 mV | 12600 mV |

## 4. 与 02G 的差别

| 项目 | 02G | 07G |
|---|---|---|
| 速度环 | 10ms，5000/288 | **保持 07F 的 50ms，5000/600** |
| 给定斜坡 | `SpdCmd→SpdRef`，100rpm/s | 非对称限速：加速 100rpm/s，减速不限 |
| 功率显示 | OLED Pin/Pout | 无，沿用 07F 速度页 |
| 速度上限 | 900rpm | **450rpm** |
| 控制对象 | 双轮速度测试车 | **完整平衡车（位置/速度/角度/角速度/转向）** |
| 测速内核 | MyEMFCalculator/MyPLL/MyHFI/ResistanceEstimator/SpeedEstimator | **同源，07G 做了中断负载修正（见 3.3.1）** |

## 5. 无感边界

- 零速时反电动势为 0，速度反馈只能靠积分起步；
- HF+EMF 低速段仍受 EMF 信噪比和在线 R 限制；
- PLL 高速段依赖 6 次换向谐波与粗估频率，快速加减速或锁错谐波时要靠
  `EP_LOOP_FN_HZ` 和粗估一致性保护恢复；
- 位置环由 `SpdAct` 累加，速度反馈偏置会转成缓慢位置漂移；
- 07G 的控制参数来自 07F/07D 的编码器/8ms EMF 整定，换成两段式测速后
  需要重新确认速度环、位置环和 PLL 切换点附近的稳定性。

## 6. 串口摇杆接收

| 参数/行为 | 值 | 说明 |
|---|---|---|
| `SER_JOY_PERIOD_MS` | 100 ms | main 固定每 0.1s 取一次摇杆 |
| 摇杆包缓冲 | `Serial_JoyPacket` | USART1 中断只保存最新一包，新包覆盖旧包 |
| 摇杆标志 | `Serial_JoyFlag` | 1=有未取走的新摇杆包；不再和 `Serial_RxFlag` 共用 |
| 调参包 | `Serial_RxPacket` | pid/slider 包仍走原缓冲；非 pid/slider 标签直接丢弃 |
| 节拍 | `Serial_JoyTick()` | TIM1 1ms 中断里累加，100ms 置一次 due |
| 主循环取包 | `Serial_JoyDueGet()` | 到点才解析 `Serial_GetJoystick()` |
| 接收诊断 | `Serial_JoyRxCnt` | ISR识别到的摇杆包计数，平衡页 `J%04d` 显示；不涨=没收到/被残包吞 |
| 残包重同步 | 包内再遇 `[` | 丢弃残包重新对齐，防止回中包被并进上一包 |
| 示波帧节拍 | `SerDue`/`SER_PERIOD_MS=25` | 40Hz，两列 `[plot,目标rpm,实际rpm]`，帧长16字节/16.67ms，留约8ms空闲；TXE中断非阻塞发送 |

## 7. 中断嵌套栈

| 项 | 值 |
|---|---:|
| `Stack_Size` | `0x1000`（4KB，原 0x400） |
| main 最大栈深（链接报告） | 536 B |
| TIM1_UP_IRQHandler 最大栈深 | 296 B |
| DMA1_Channel1_IRQHandler 最大栈深 | 116 B |
| 最坏嵌套 + 两次异常压栈 | 约 1KB |

高转速时 `PllRun=1`，20kHz DMA 中断会多走 EMF/PLL 采样链，栈深从低转速
时的较短路径增加到 116B；与原 1KB 栈叠加正好接近/越界，表现为高速时
OLED、按键、串口全部停住的随机死机。栈已扩到 4KB。
