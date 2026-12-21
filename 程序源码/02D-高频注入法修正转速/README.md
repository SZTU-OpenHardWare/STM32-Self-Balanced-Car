# 02D 高频注入法修正转速

在 02C 基础上新建的验证工程：

- **速度环反馈使用“高频注入 + 反电动势”测得的转速**；
- **电枢电阻 Ra 由 500Hz 注入实时估计**，每 2ms 更新一次，在线进入 EMF 公式；
- **编码器不再参与速度环控制**，只作为对照基准；
- 速度界面同时显示：
  - 编码器测速 `EncRPM`
  - EMF+高频注入测速 `EMF+HF`
  - 两者相对误差 `Err%`
  - 在线估出的左右 `R mOhm`

## 一、和 02C 的关键区别

02C 用“EMF 快通道 + 编码器慢融合”做反馈，本工程把编码器从反馈路径拿掉：

```text
02C：SpdAct = EMF + 编码器融合修正
02D：SpdAct = EMF（8ms 低通，Ra 由高频注入在线修正）
     EncSpd = 编码器，仅显示/算误差
```

这样速度环真正闭环在“高频注入 + 反电动势”这一路测速上；编码器只负责告诉你它测得准不准。

## 二、数据通路

```text
20kHz 电流环 + 500Hz ±360CCR 注入
        │
        ├─ 40点(2ms)同步缓冲：实际总CCR u、逆滤波电流 i
        │
        ├─ RL 最小二乘 → RIdL_mOhm / RIdR_mOhm（每2ms慢平滑）
        │
        └─ 2ms平均 u/i + 在线R → GetSpeed_FromEMF_Avg()
                                      │
                                      └─ EmfSpdL / EmfSpdR（500Hz更新）
                                              │
                                     SpeedLoop_FilterTick() 8ms低通
                                              │
                                         SpdFilt (Q4)
                                              │
                                    SpdAct = SpdFilt >>4
                                              │
速度环 PI（10ms，反馈只用8ms平滑后的EMF）→ CurRef
```

关键点：

1. **速度控制界面自动开注入**：`Menu_Enter(MENU_SPD_CTRL)` 里调用 `RId_SetEnable(1)`。
2. **2ms 平均扣掉 500Hz 注入**：2ms 正好是 500Hz 的一个周期，所以 EMF 测速用平均后的端电压/电流，而不再用 1ms 瞬时电流。
3. **在线 R 进 EMF 公式**：
   ```text
   n = (U_avg − I_avg · R_online) / Ce
   ```
   `R_online` 无效时退回 `EMF_RA_MOHM_L/R` 冷态宏。
4. **编码器不参与 `SpdAct`**，只计算 `EncSpd`。

## 三、速度界面

进入速度控制（K2）后：

```text
Speed Ctrl 02D
RefRPM :L+0000 R+0000
EncRPM :L+0000 R+0000
EMF+HF :L+0000 R+0000
Err%   :L+0000 R+0000
R mOhm:L2650 R2820
K2:+10 K3:-10
K4:Quit
```

- `EncRPM`：编码器仍按 **50ms** 窗口测速，输出轴 rpm（1计数≈2.94rpm，只作显示对比）。
- `EMF+HF`：本工程速度环实际使用的反馈速度，输出轴 rpm，8ms 低通后显示。
- `Err%`：`(EMF+HF − 编码器) / |编码器| × 100%`。
  - 正：EMF 比编码器更正（正转时更高、倒车时更不负）。
  - 负：EMF 比编码器更负（正转时更低、倒车时更负即幅值更大）。
  - **编码器为 0 时不计算，显示 `--`**；只要有一路为 0 就只显示另一路或 `--`。
- `R mOhm`：当前在线 R 估计，用于 EMF 修正。

## 四、除零保护

计算函数在 `User/main.c`：

```c
if (Ref == 0) { *Valid = 0; return 0; }
Den = (Ref < 0) ? -Ref : Ref;
Err = (Est - Ref) * 100 / Den;
```

- 分母使用 `|EncSpd|`；
- 编码器为 0 时直接返回无效，不执行除法；
- 结果限幅 ±9999%；
- 显示层用 `Valid` 决定显示 `--`，不会出现除零异常。

## 五、串口示波帧

串口帧改为：

```text
[plot, 左编码器, 左EMF+HF, 左相对误差%, 右编码器, 右EMF+HF, 右相对误差%]
```

速度单位 rpm；编码器为 0 时误差列送 0。OLED 上仍显示 `--` 表示无效。

## 六、参数与编译

`Hardware/Motor.h`：

| 宏 | 左 | 右 |
|---|---:|---:|
| `EMF_RA_MOHM` | 2650 mΩ | 2820 mΩ |
| `EMF_CE_UV_PER_RPM` | 9648 µV/rpm | 9926 µV/rpm |
| `EMF_TE_US` | 820 µs | 803 µs |
| `EMF_L_UH` | 2173 µH | 2264 µH |
| `EMF_VBUS_MV` | 12600 mV | 12600 mV |

- R 估计逆滤波：`RID_TAU_Q10 = 1024`，即 100µs（1k×100nF）。
- 速度环周期 `SL_TS_MS = 10ms`；编码器采样周期仍是 `SL_ENC_TS_MS = 50ms`。
- 速度环 PI：`SL_KP_Q12 = 12000`，`SL_KI_Q12 = 12880`，**10ms 节拍，PID 系数不缩放**。
  - `SL_KI_Q12` 是每拍积分系数；保持 50ms 时的值不变后，每 10ms 执行一次，等效积分速率是原来的 5 倍。
  - 这是当前整定的有意选择，不要再按周期比例自动缩放。
- R 估计 L 使用 `EMF_L_UH_L/R`，不直接使用 Te。

编译结果：

```text
Program Size: Code=25510 RO-data=3202 RW-data=248 ZI-data=4072
Project.hex = 81501 B
0 Error(s), 0 Warning(s)
```

校验脚本：

```text
python _verify_02d.py   # 38 PASS / 0 FAIL
python _verify_rid.py   # R模型 + 2ms平均、在线R进入EMF
```

## 七、仍需注意

1. **Ce 仍是冷态标定值**。R 在线修正解决铜温漂；磁钢 `Ce` 温漂、MOS 压降等慢偏置仍会进入 EMF，速度环积分可以压掉，但低速/大电流时精度仍受限。
2. **电流环 PI 增益仍是旧对象整定值**，新电机（Ra=2.65/2.82Ω、L=2.173/2.264mH）下没有重算 2943/293。
3. 速度环当前 Kp/Ki 为用户整定值（`12000/12880`），周期 10ms，PID 系数不缩放；上板先从 100~200rpm 小给定试，抖动大先降 `SL_KP_Q12`。
4. 高频注入会带来 500Hz 电流纹波和轻微噪声；EMF 用 2ms 平均 + 8ms 低通。编码器采样保持 50ms（`SL_ENC_TO_RPM_Q12=12042`），只用于显示/相对误差，不参与速度环反馈。
5. 02C 的 R 测试菜单 K1 保留，进速度控制 K2 时注入也会自动打开。

## 八、文件入口

- [User/main.c](User/main.c)：速度界面、相对误差显示、注入使能、串口帧
- [Hardware/SpeedLoop.c](Hardware/SpeedLoop.c)：纯 EMF+HF 速度反馈，编码器仅显示
- [Hardware/CurrentLoop.c](Hardware/CurrentLoop.c)：500Hz 注入 + R 估计 + 2ms 平均 EMF 更新
- [Hardware/Motor.c](Hardware/Motor.c)：`GetSpeed_FromEMF_Avg()`
- [Hardware/Motor.h](Hardware/Motor.h)：电机参数
- [_verify_02d.py](_verify_02d.py)：结构与公式校验
