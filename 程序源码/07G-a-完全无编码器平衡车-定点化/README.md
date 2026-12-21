# 07G-a-完全无编码器平衡车（TIM1 定点化）

由 `07F-无感测速+高频注入修正电阻` 复制，**保持 07F 的完整平衡车控制环**，
把测速程序架构换成 `02G-完全无编码器测速` 的 02G 两段式架构。

- 编码器：仍然完全不初始化、不读取，工程中也没有 `Encoder.c/h`；
- 控制环：电流环 20kHz、速度环/位置环 50ms、角度环/角速度环/转向环 1ms；
  控制结构、PID/滤波参数沿用 07F 的 1ms 版本；
- 测速链：`MyEMFCalculator` + `MyPLL` + `SpeedEstimator` + `MyHFI` + `ResistanceEstimator`；
- 速度反馈：两段式 `SenSpd` → `SpdAct`，速度页和直立页共用；
- 02G 的 10ms 速度环、100rpm/s 给定斜坡、OLED 功率显示没有搬入；本工程继续使用
  07F 的 50ms 速度环和 5000/600 整定；速度给定使用非对称限速
  （加速 100rpm/s、减速不限）。

## 0. 相对 07G 的定点化改动

`07G-a` 由 `07G-完全无编码器平衡车` 复制，控制结构和 07G 保持一致，只把
TIM1 ISR 可达路径里原本的软浮点运算改成定点：

- `MyPLL` 的 `f_int/f_est/f_out/f_coarse/f_cutoff` 从 float 改为 Q4 Hz，
  鉴相误差用 Q12 rad；`kp=40Hz/rad`、`ki*Ts=7.85398Hz/(rad·s)` 折成整数
  乘移常数；
- `MyPLL` 输出接口改为 `int16_t` rpm，`SetCoarseRpm/SeedRpm` 接口也改为
  `int16_t`，`SpeedEstimator` 不再做 `float` 转换和浮点比较；
- PLL 高通/低通系数查表改为整数 Q4 截止频率索引，运行期不再有
  `expf/fabsf`；`MyPLL_Init` 的 PD 系数直接写成 Q12=704；
- 100 点平均电流在 TIM1 里只更新 `CurAvgRaw_L/R`，ADC 原始值到 A 的浮点
  换算移到主循环 OLED 电流页，主循环不影响 TIM1 中断时间；
- `_verify_07g.py` 增加最终 map 可达性检查，确认
  `TIM1_UP_IRQHandler` 可达函数没有 `__aeabi_f*` 软浮点调用。

剩余浮点只在非 ISR 路径：例如主循环 OLED 电流页的 `ADC_RawToCurrentA()`、
`LSM6DS3_AccToG()/LSM6DS3_GyroToDPS()`、OLED 浮点格式化，以及主循环的
Ce/Te 参数测量显示；这些不在 TIM1 中断里，不会占用 1ms 预算。

## 一、和 07F / 02G 的关系

| 项目 | 07F | 07G |
|---|---|---|
| 控制环 / 姿态 / 转向 / 位置 | 07F 原始版本 | **结构保持，1ms 版本；PID/滤波参数原样保留** |
| 速度反馈链 | `SpeedObserver`：2ms EMF + 在线 R + 8ms 低通 | **02G：HF+EMF 与 EMF+PLL 两段式** |
| 20kHz 瞬时 EMF | 无 | **MyEMFCalculator 4 点平均 → 5kHz MyPLL** |
| 高频注入 | 旧 RId 全局注入 | **MyHFI 按轮使能 + ResistanceEstimator** |
| 两段式切换 | 无 | **HF+EMF >220rpm 进 PLL，PLL <200rpm 回 HF+EMF** |
| 速度环 | 50ms，Kp=5000，Ki=600 | **保持 50ms、5000/600** |
| 编码器 | 无 | **仍然无** |

注意：02G 的 10ms `SpeedLoop`、速度给定 100rpm/s 斜坡和功率显示是 02G 自己的
功能；07G 的定位是“把 02G 的测速内核放进 07F 平衡车”。控制结构不变，
最终保持 TIM1 1ms 中断；PID/递归滤波参数恢复为原 1ms 版本。

## 二、测速数据通路

```text
20kHz DMA 电流环
  ├─ SpeedEstimator_SampleEmf()
  │     └─ MyEMFCalculator_Sample()
  │           ├─ 100µs RC 逆滤波
  │           ├─ E = U - I·R_macro - L·di/dt
  │           └─ 4 点平均 → 5kHz EMF → MyPLL_Sample()
  ├─ ResistanceEstimator_Sample()：填 40 点 / 2ms 窗口
  ├─ 电流环 PI
  └─ MyHFI_AddToDuty(HfiEnL, HfiEnR, ...)：按轮叠加 500Hz 注入

TIM1 1ms（1kHz 中断）
  ├─ SpeedEstimator_Tick1ms()：HF+EMF 低速输出一阶平滑（每 1ms）
  ├─ 每 10ms：SpeedEstimator_Update10ms()
  │     └─ HfEmf / Pll 两段式切换 → SenSpd / SenMode / HfiEn
  │
  ├─ 每 1ms：ResistanceEstimator_BackgroundTask() 处理
  │     └─ 返回新 2ms 窗时更新平均 U/I 和在线 R
  │
  ├─ 每 1ms：SpeedEstimator_UpdateOneWheel()（左右轮交替）
  │     └─ 每拍只更新一轮：在线 R → EmfSpd；PllRun 时宏 R → 6 次谐波粗估
  │        → 该轮 PLL 播种/环路 → PllSpd；单轮仍 2ms、最多 2 次 CalcRpm
  │
  └─ 每 50ms：SpeedLoop_UpdateRamp() → SpdRefCmd
        │     加速（幅值增大）限 100rpm/s，减速（幅值减小/回零）不限；
        │     反向时先回 0，下拍再按加速限速走
        └─ SpeedLoop_Update()
              ├─ SpdAct = SenSpd
              ├─ 速度页：SpdRefCmd - SpdAct → 50ms 速度 PI → CurRef
              └─ 直立页：Balance 的 50ms 速度/位置环使用同一 SpdRefCmd/SpdAct
```

关键点：

1. 20kHz 只做 `MyEMFCalculator_Sample()` 和 `ResistanceEstimator_Sample()` 的定点计算；
   40 点 RL 最小二乘放在 2ms 后台，避免挤占 50µs 的电流环节拍。
   低速 HF+EMF 轮的瞬时 EMF 只在 `|HfEmfSpd| >= 120rpm`（`PLL_RUN_RPM`）时才开始跑，
   降到 100rpm（迟滞 20rpm）才停，给 >220rpm 的 PLL 段留 100rpm 预启动余量；
   低于门限且未进 PLL 段的轮跳过 20kHz 瞬时 EMF/PLL 计算，避免静止/慢速时白白占用主循环。
2. HF+EMF 低速段用 **在线 R**；PLL 粗估用 **宏定义 R**，与 02G 一致。
3. PLL 模式下对应轮的 `HfiEn=0`，避免 500Hz 注入进入 PLL；HF+EMF 轮保留注入。
4. 两段式切换阈值：HF+EMF 段用 HF+EMF 轮速判断，`>220rpm` 进 PLL；
   PLL 段用 PLL 轮速判断，`<200rpm` 回 HF+EMF；连续 5 拍确认，两轮独立。
   **PLL 保护**：切入 PLL 还要求 `MyPLL_IsValid()` 为真且 `PllSpd>=200rpm`；
   PLL 段若失锁/幅值无效，先立即把 `SenSpd` 回退到 HF+EMF 值（不喂假零速），
   再经 5 拍确认切回 HF+EMF 段。
5. `SpdAct` 仍由 `SpeedLoop_Update()` 在 50ms 控制节拍里从 `SenSpd` 更新，
   所以 07F 的速度环、位置环、OLED 和串口看到的反馈来源统一。
6. 低速 HF+EMF 的 1ms 一阶滤波恢复为 `SPD_FILT_SHIFT=3`（τ≈7ms），
   不再沿用 02G 的 τ=32ms；07F 的 50ms 速度环是在 8ms 量级反馈下整定的。
7. 2ms PLL 中断里不再调用 `atan2f`：鉴相改为 12 级整数 CORDIC
   `MyPLL_Atan2Q12()`；EMF 高通/低通系数改为查 2Hz 步长的 Q15 表
   （`MyPLL_AlphaTable.h`），2ms 中断里彻底没有 `expf` 软浮点调用
   （`expf` 只在初始化 I/Q 低通系数时用一次）。
8. 速度指令非对称限速：原始目标仍在 `SpdRefL/R`，实际进速度环/直立环的是
   `SpdRefCmdL/R`；加速（幅值增大）限制 100rpm/s（50ms 一拍 5rpm），
   减速（幅值减小或回零）不限制；目标反向时先回 0，再从 0 按加速限速
   走向目标。OLED 的 `RefRPM`/`Spd` 显示限速后的 `SpdRefCmd`。

## 串口摇杆接收

- USART1 中断只负责拼包：`[joystick,...]` 包单独存进最新一包缓冲
  `Serial_JoyPacket`，并置 `Serial_JoyFlag`；新包可以直接覆盖旧包，
  不再因为上一包没被主循环取走而拒绝新的包头；
- `pid/slider` 等调参包仍走 `Serial_RxPacket`，与摇杆包分流；
- 接收状态机在包内再次遇到 `[` 时会丢弃残包并重新对齐（防止上一包丢字节后，
  下一包回中指令被拼进残包）；这个 bug 会让摇杆回中那包丢失，车保持上一速度；
- 平衡页第 56 行 `J%04d` 是 ISR 识别到的摇杆包计数：摇杆回中后这个数还在涨，
  说明包确实进了 MCU；不涨就是没收到/被残包吞掉；
- main 在 TIM1 的 1ms 中断里调用 `Serial_JoyTick()` 累加 100ms，
  主循环用 `Serial_JoyDueGet()` 固定每 0.1s 取一次最新摇杆包并写入
  `SpdRef/YawRef`；
- 发送端（手机 App）也按 0.1s 发一包时，即使主循环正被 OLED/printf
  占用，也不会因为旧包未取走而把新摇杆包挡在门外；取到的始终是最新一包。

## 诊断指示（临时）

- 板载 LED（PC13）由 TIM1 中断翻转：
  - **1Hz 慢闪**：TIM1 1kHz 中断存活且没有 1ms 超时，主循环心跳也正常；
  - **10Hz 快闪**：`ISRError=1`（TIM1 超时），或主循环心跳连续 500ms 不变
    （主循环被卡住/饿死）；看页面上的 `Err` 区分；
  - **不闪**：CPU 已停（HardFault 或时钟停止），不是主循环慢。
- 平衡页第 40/48 行显示 `ISR %03dus Err %d` 和 `Mode L%c R%c`。
  卡死时记录最后显示的 ISR 时间和 Err，以及 LED 是否还在闪，
  用于区分“控制中断还在跑、主循环被卡/饿死”和“CPU 挂死”。
  `ISRError` 只保持 500ms，进菜单时也会清零，避免旧模式残留造成假报警；
  平衡页第 56 行 `T%05d J%04d` 中，`T` 是主循环心跳，数字不再增加即主循环停了；
  `J` 是摇杆包计数。
- 示波帧已从阻塞 `printf` 改为 `Serial_SendScope()`：主循环只填帧、由 TXE
  中断逐字节发送，不再每次主循环等 9600 串口约 17ms；这同时消除了
  “主循环卡在串口发送等待、控制中断还在跑”的路径。
- 示波帧由 TIM1 的 25ms 节拍（`SerDue`）限速到 40Hz；两列
  `[plot,目标转速,实际转速]`，单位 rpm，一帧 16 字节、线上 16.67ms、留约 8ms
  空隙；不会因为主循环变快而连续占满串口/蓝牙发送，挤掉摇杆接收。
- **角度指令诊断**：平衡页第 8 行改为 `Pitch%+05d Ref%+05d`（实测角/角度指令
  `BalThetaRef`），第 48 行改为 `Cmd%+05d P%+05d`（低通前速度/位置环合成与
  位置环输出），原 `Mode L/R` 移到第 0 行状态后。偏航仍在 OLED 第 16 行显示；
  串口示波改为目标转速/实际转速两列（rpm）。
- **重进/启停状态清零**：进入/退出直立页、K1 启停、倒地保护都会调用
  `Balance_ClearCommandState()`，把 `SpdCmdRaw/SpdCmdQ4/PosCmdRaw/PosErr/
  BalThetaRef/BalRateRef` 一起清零；重进页面时 Cmd/P/Ref 不再显示上次残留。
- 2ms 电阻估计：PLL 轮已关闭 500Hz 注入，对应轮的 40 点 RL 最小二乘
  直接跳过，只保留 2ms 平均 U/I；省掉 64 位除法和两遍 40 点循环。

## 三、模块入口

| 文件 | 作用 |
|---|---|
| `Hardware/MyEMFCalculator.c/.h` | 20kHz 瞬时 EMF、RC 逆滤波、R/L 补偿、4 点平均、2ms 平均 EMF 转速 |
| `Hardware/MyPLL.c/.h` | 5kHz 正交 PLL、EMF 高通/低通、PI 环路、粗估一致性保护 |
| `Hardware/MyPLL_AlphaTable.h` | 高通/低通系数 Q15 查找表（0.8× / 1.5×粗估频率），运行时无 expf |
| `Hardware/MyHFI.c/.h` | 500Hz ±360CCR 注入、按轮使能 |
| `Hardware/ResistanceEstimator.c/.h` | RC 逆滤波、40 点 RL 最小二乘、在线 R、2ms 平均 U/I |
| `Hardware/SpeedEstimator.c/.h` | HF+EMF、EMF+PLL、两段式切换、SenSpd/SenMode/HfiEn |
| `Hardware/SpeedLoop.c/.h` | 07F 的 50ms 速度 PI；`SpdAct = SenSpd` |
| `Hardware/CurrentLoop.c` | 20kHz 电流环、EMF/PLL 采样、电阻窗口、按轮 HFI |
| `User/main.c` | 1ms/2ms/10ms/50ms 调度、菜单启停注入、显示与平衡控制 |

旧的 `SpeedObserver.c/.h`、旧 `RId_*` 接口和 `Ra_mOhm_*` 变量已从 07G 删除。

## 四、保留的 07F 控制参数

- 电流环 20kHz，PID 仍为 `Kp_Q12=2844 / Ki_Q12=157`；
- 速度环 50ms，`Kp_Q12=5000 / Ki_Q12=600`；
- 角度环、角速度环、转向环 1ms；Kp/Ki 恢复原 1ms 参数（PidRate KiQ=1、PidYaw KiQ=8）；
- 俯仰指令低通、角速度环超前/滞后、姿态解算与速度滤波恢复原 1ms 系数；
- 速度上限 `MAX_SPEED_RPM=450`；
- 注入使能：速度页和直立页打开，离开页面自动关闭。

## 五、构建与验证

Keil ARMCC V5.06 update 5：

```text
Program Size: Code=29768 RO-data=5088 RW-data=412 ZI-data=7196
0 Error(s), 0 Warning(s)
```

07G-a 的架构校验：

```text
python _verify_07g.py
=== 89 PASS / 0 FAIL ===
```

R 估计和偏航环模型继续使用 07F 的脚本：

```text
python _verify_rid.py    # R 平均模型，2633/2800 mΩ，误差 -0.64%/-0.71%
python _verify_yaw.py    # 偏航角速度换算与 1ms 转向环模型
```

## 六、上板前注意

1. 07G 的速度反馈动态已从“EMF + τ=8ms 低通”改成“HF+EMF / EMF+PLL 两段式”，
   07F 的 50ms 速度环/位置环参数需要重新确认，尤其是 PLL 切换点附近。
2. TIM1 保持 1ms（1kHz）：IMU/姿态/角度环/角速度环/转向环 1ms；2ms PLL/电阻、
  10ms 切换、50ms 速度/位置环仍按原间隔。PID、俯仰指令低通、超前/滞后、
  姿态解算和速度滤波均为原 1ms 参数，不再使用 2ms 折算版。
  07G 上板实测最长约 560µs；07G-a 的定点化效果需重新上板用 OLED 的
  `ISR %03dus` 确认，`Err` 应保持 0。
3. PLL 模式下对应轮的注入关闭，在线 R 可能不再持续更新；HF+EMF 轮仍需注入。
    PLL 粗估使用 `Motor.h` 的宏定义 R，不依赖在线 R。
4. SpdAct 在 50ms 控制节拍更新，02G 测速内核内部按 1ms 平滑/2ms PLL/10ms 切换运行；
   不要因为 `SpdAct` 刷新慢而误判 PLL 的 2ms 环路节拍。
5. 速度给定已加入非对称限速（加速 100rpm/s、减速不限），但使用的不是 02G 的
   对称斜坡；原始遥控器/按键目标仍写入 `SpdRef`，限速后为 `SpdRefCmd`。
6. OLED 速度页仍沿用 07F 的布局，只把在线 R 显示源改为新的 `RIdL_mOhm/RIdR_mOhm`；
   标题改为 `Speed Ctrl 07G`。串口改为 `[plot,目标转速,实际转速]` 两列帧，
   单位 rpm；目标取限速后的 `SpdRefCmd` 两轮平均，实际取 `SpdAct` 两轮平均。
7. **中断嵌套栈已从 1KB 扩到 4KB**：`Start/startup_stm32f10x_md.s` 的
   `Stack_Size=0x1000`。07G 最坏嵌套是主循环 536B + TIM1 296B + 嵌套的
   20kHz DMA 中断 116B + 两次异常压栈约 68B，合计接近 1KB；原来正好卡在
   1KB 边界，高转速时 `PllRun=1` 让 DMA 中断多走 EMF/PLL 栈，叠加后会
   溢出并随机死机（OLED/按键/串口全停）。扩到 4KB 后余量充足。

## 七、文件入口

- [User/main.c](User/main.c)：菜单、外设和 1ms/2ms/10ms/50ms 调度
- [Hardware/SpeedEstimator.c](Hardware/SpeedEstimator.c)：02G 两段式测速
- [Hardware/MyEMFCalculator.c](Hardware/MyEMFCalculator.c)：20kHz 瞬时 EMF
- [Hardware/MyPLL.c](Hardware/MyPLL.c)：5kHz PLL 内核
- [Hardware/MyHFI.c](Hardware/MyHFI.c)：500Hz 注入
- [Hardware/ResistanceEstimator.c](Hardware/ResistanceEstimator.c)：在线 R
- [Hardware/SpeedLoop.c](Hardware/SpeedLoop.c)：50ms 速度环 PI
- [Hardware/Balance.c](Hardware/Balance.c)：直立/位置/转向/角度环
- [Hardware/Attitude.c](Hardware/Attitude.c)：1kHz IMU 与姿态解算
- [_verify_07g.py](_verify_07g.py)：07G 结构/调度/控制保留校验
