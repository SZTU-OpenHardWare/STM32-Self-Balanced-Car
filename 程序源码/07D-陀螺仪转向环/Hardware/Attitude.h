#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include <stdint.h>

/*==============================================================================
  俯仰角解算模块（纯整数定点，无浮点、无 FPU 依赖）

  角度单位统一为 int16 定点：
      -32768 ↔ -180.0°，0 ↔ 0°，32767 ↔ +179.99°
      1 LSB = 360/65536 = 0.0054932°

  算法结构（与"1-平衡车程序框架"一致）：
      ① 加速度计角度：MyAtan2(前向分量, 竖直分量)，静态准、动态抖
      ② 陀螺仪角度：以上一拍融合角为锚点 + 本拍角速度增量，动态准、会漂
      ③ 互补滤波：静止时以陀螺为主（加速度计仅占 3%），
         角速度越大越压低加速度计权重，抑制振动与冲击

  与参考工程的两处差异（因硬件换了）：
      · 陀螺增量精度由 10 倍提高到 1000 倍：本板 245dps 量程 + 1ms 周期，
        单拍增量只有 1.59 个 16 位 LSB，用 10 倍精度会被整数截断成 0
      · 自适应权重的角速度按 0.1°/s 归一化：参考工程直接拿 MPU6050 的
        原始 LSB 当阈值，两片传感器灵敏度差 7 倍，照搬会让权重掉得过快
==============================================================================*/

/*---------------- 轴映射：按本板实际安装方向修改 ----------------
  上板自检方法：把车体绕横轴（左右轮连线）前后倾斜，
  看 OLED 上的 Pitch 是否跟着连续变化：
      · 变化正常、符号相反 → 改对应 SIGN 宏
      · 几乎不变、改横滚才变 → 说明前向/竖直轴选错了，改 AXIS 宏
  AXIS 取值：0=X  1=Y  2=Z
  本板实测（2026-12-08，原始值页读数，1g=16393）：
      直立静止：AZ≈+16384，AY≈0        → 竖直轴是 Z
      放倒（车头向下）：AZ≈0，AY≈-16384 → 前向轴是 Y，且前倾时 AY 为负
      后仰：GX 变化最大                 → 俯仰角速度轴是 X
  故前向分量取 Y、竖直分量取 Z、陀螺取 X。
  注意与参考工程（MPU6050 版，AccX/AccZ + GyroY）不同，照抄会把横滚当俯仰。

  极性（2026-12-09 定稿）：
      约定"前倾时俯仰角为负"，于是把前向分量 AY 反号（+1），陀螺保持正号不动。
      ★ 这两个 SIGN 宏必须同号。设前倾角 φ>0，本板实测前倾时 AY 与 GX 都是负值，
        于是  加速度计角 ≈ -FWD_SIGN·φ，陀螺增量 ≈ -GYRO_SIGN·φ̇，
        要两路同向，只能 FWD_SIGN == GYRO_SIGN。
      一旦两宏反号，3% 的加速度计修正和 97% 的陀螺积分就互相拉扯：
      静止时看不出，一动就往错误方向漂，直立环那边还会 P 项反号、D 项不反。
      原始值页的 AY / GX 是传感器直出的读数，不受这两个宏影响 */
#define ATT_ACC_FWD_AXIS	1		/* 车头方向的加速度轴：Y（俯仰绕 X 轴，重力落在 Y-Z 平面） */
#define ATT_ACC_UP_AXIS		2		/* 竖直方向的加速度轴：Z（直立时竖直向上） */
#define ATT_GYRO_AXIS		0		/* 俯仰角速度对应的陀螺轴：X（绕 X 轴旋转即俯仰） */
#define ATT_GYRO_YAW_AXIS	2		/* 转向（偏航）角速度轴：Z（绕竖直轴旋转即转向）。
									   本板 X 向右、Y 向前、Z 向上，右手系下
									   向右转 = 绕 +Z 顺时针 = GZ 为负。
									   控制层用 BAL_YAW_SIGN 翻成"右转为正" */

#define ATT_ACC_FWD_SIGN	(+1)	/* 前向分量符号：由 (-1) 改为 (+1)，俯仰角整体反号 */
#define ATT_ACC_UP_SIGN		(+1)	/* 竖直分量符号：AZ 竖直向上为正，不翻 */
#define ATT_GYRO_SIGN		(+1)	/* 陀螺符号：必须与上面的前向分量同号，所以不翻。
									   本板前倾时 GX 为负，与 AY 同号 */

/*---------------- 传感器刻度（与 LSM6DS3_Init 的量程一一对应） ----------------
  改量程时这三处必须同步改，否则角度会按比例错：
      加速度：LSM6DS3_XL_SENS_MG
      陀螺  ：LSM6DS3_G_SENS_MDPS
      本文件：ATT_ACC_1G_LSB / ATT_GYRO_MDPS */
#define ATT_ACC_1G_LSB		16393	/* ±2g / 0.061mg per LSB → 1000/0.061 = 16393 */
#define ATT_GYRO_MDPS		875		/* ±245dps / 8.75mdps per LSB → 8.75×100，单位 0.001dps */

/*---------------- 机械中值（IMU 相对机械直立的安装倾角） ----------------
  物理直立（车体在平衡点）时，传感器并不读 (AY=0, AZ=1g)，而是重力在传感器
  自己的坐标系里偏了 θc：绕左右轴（X）转过的角度。于是该姿态下

      AY = 1g·sin(θc) = +972      AZ = 1g·cos(θc) = +16364
      GX 只测到真俯仰角速度的 cos(θc) 分量

  θc = 619 个角度LSB = 619×360/65536 = 3.4003°（与 BAL_MECH_CENTER 同一数值，
  Balance.h 直接引用本宏，不要再写第二份 619）。

  三个派生常数（改 ATT_MECH_CENTER_LSB 必须同步重算，都按上面的 1g=16393 推）：
      16393×cos(3.4003°) = 16364.14  → 16364
      16393×sin(3.4003°) =   972.29  →   972
      1/cos(3.4003°)      = 1.001765  → Q12 = 4103
  θc 取负（读数偏向反方向）时，972 / 4103 两个数要按 -θc 重算，16364 不变。 */
#define ATT_MECH_CENTER_LSB	619		/* 机械中值，角度LSB，前倾为正 */
#define ATT_ACC_FWD_AT_CTR	972		/* 该姿态下前向加速度理想值 1g·sin(θc) */
#define ATT_ACC_UP_AT_CTR	16364	/* 该姿态下竖直加速度理想值 1g·cos(θc) */
#define ATT_GYRO_CTR_Q12	4103	/* 陀螺增益修正 1/cos(θc)，Q12 */

/*---------------- 解算参数 ----------------*/
/* 采样周期，单位 us。姿态解算仍按 1ms 一拍（System/Timer.c 里 ARR=500-1、PSC=72-1
   是 500us 中断，main.c 里 2 分频后才调 Att_Update），所以这里仍是 1000 */
#define ATT_DT_US			1000

/*---------------- IMU 前置一阶低通（2kHz 采样，六轴各自独立） ----------------
  计算法：
  传感器读取跑 2kHz（500us 一拍），每个轴读出来先过一阶低通再交给解算：
      α = Ts/(τ+Ts) = 500us/(2000us+500us) = 0.2
  取 51/256 = 0.19922 → τ = 500us×(1-α)/α = 2010us，与 2ms 差 0.5%
  分母取 2 的幂，右移代替除法；状态量再放大 2^6 保精度，避免小差值被截断成 0
  对应截止频率 fc = 1/(2πτ) ≈ 79Hz，500Hz 处约 -16dB，1kHz 处约 -22dB
  代价：τ 每翻一倍，fc 降一半、群延时约等于 τ，直立环带宽内的相位滞后随之加大 */
#define ATT_LPF_ALPHA_NUM	51
#define ATT_LPF_ALPHA_DEN	256
#define ATT_LPF_STATE_SHIFT	6

/* 陀螺增量系数：inc(1000x 角度单位) = GyroRaw × NUM / DEN
   推导：1 LSB = 8.75 mdps = 0.00875 °/s
         1ms 转过 8.75e-6 °
         1 个 16 位角度单位 = 360/65536 = 5.493164e-3 °
         → 增量 = 8.75e-6 / 5.493164e-3 = 1.59289e-3 个 16 位单位
         → 1000 倍精度 = 1.59289
         15929/10000 = 1.5929，相对误差 6e-6，1°/s 跑 1 秒误差 0.00004°
   改 ATT_DT_US 或 ATT_GYRO_MDPS 后要重算这两个数 */
#define ATT_GYRO_INC_NUM	15929
#define ATT_GYRO_INC_DEN	10000

/* 互补滤波基准权重：静止时加速度计占比 = ATT_ALPHA_BASE/1000
   30 → 3%，时间常数 τ = dt/α = 1ms/0.03 ≈ 33ms
   调大：收敛快、但静态抖动和冲击引入的误差更明显
   调小：平滑、但长时间倾斜后回正变慢 */
#define ATT_ALPHA_BASE		30

/* 零偏校准采样点数：1kHz 下 1000 点 = 1 秒。两步各自采满这么多点 */
#define ATT_CAL_SAMPLES		1000

/*---------------- 零偏校准分两步：陀螺 / 加速度计 ----------------
   为什么拆开：
     · 陀螺零偏与车体姿态无关，静止（不转动）随时能测；
     · 加速度计零偏要求车体摆在"物理直立"（与机械中值一致），
       摆错姿态等于把那个姿态当成中值，立起来后角度整体偏 θc 的差额。
   拆成两个任务后，可以先原地校陀螺，再把车摆好校加速度计：
   不必为了校陀螺先把车摆正，摆车时的手抖也污染不到陀螺的采样。
   两步各写各的分量，互不清零：
     ATT_CAL_GYRO 只写 Att_Offset[2]（07D/7E 连 Att_OffsetYaw 一起）；
     ATT_CAL_ACC  只写 Att_Offset[0] / Att_Offset[1]。
   所以第二段不会清掉第一段的结果，重做一段也不会把另一段打回未校准 */
#define ATT_CAL_NONE	0		/* 没在校准 */
#define ATT_CAL_GYRO	1		/* 只校陀螺零偏（07D/7E 连偏航陀螺一起） */
#define ATT_CAL_ACC		2		/* 只校加速度计零偏（前向、竖直两轴） */

/*---------------- 对外变量（ISR 写入、主循环读取） ----------------*/
extern volatile int16_t Att_Acc16;			/* 加速度计单次解算角 */
extern volatile int16_t Att_Gyro16;			/* 陀螺积分角 */
extern volatile int16_t Att_Pitch16;		/* 互补滤波融合角（对外主输出） */
extern volatile int16_t Att_GyroRaw;		/* 本拍俯仰轴角速度，已减零偏、已乘符号 */
extern volatile int16_t Att_YawRaw;			/* 本拍偏航轴（GZ）角速度，已减零偏，陀螺LSB。
											   符号跟传感器原始 GZ 一致（本板右转为负），
											   控制层再乘 BAL_YAW_SIGN 翻成右转为正 */
extern volatile uint8_t Att_CalibFlag;		/* 1=正在校准，此时请保持车体静止 */
extern volatile uint8_t Att_CalibKind;		/* 正在校哪一步：ATT_CAL_GYRO / ATT_CAL_ACC / ATT_CAL_NONE */
extern volatile uint16_t Att_CalibCnt;		/* 校准进度，0~ATT_CAL_SAMPLES */
extern volatile int16_t Att_Offset[3];		/* 零偏：[0]前向加速度 [1]竖直加速度 [2]俯仰陀螺 */
extern volatile int16_t Att_OffsetYaw;		/* 偏航陀螺零偏，陀螺LSB（与 Att_Offset[] 分开存） */
extern volatile int16_t Att_AccFlt[3];		/* 低通后的加速度三轴，2kHz 刷新 */
extern volatile int16_t Att_GyroFlt[3];		/* 低通后的陀螺三轴，2kHz 刷新 */

/*---------------- 接口 ----------------*/
void Att_Init(void);

/* 2kHz 调用：六轴各做一次一阶低通（τ=2ms）。
   放在 LSM6DS3_ReadAxes 之后、Att_Update 之前；首次调用用原始值预置滤波器状态，
   避免上电瞬间从 0 慢慢爬上来 */
void Att_FilterAxes(const volatile int16_t *Acc, const volatile int16_t *Gyro);

/* 1kHz 调用（放在 TIM1 中断的 1ms 分频分支里）。Acc/Gyro 传低通后的
   Att_AccFlt / Att_GyroFlt；模块不直接碰 SPI，传感器与算法解耦，换 IMU 时只改上层读取 */
void Att_Update(const volatile int16_t *Acc, const volatile int16_t *Gyro);

/* 启动零偏校准，Kind 决定校哪一路（两步互不影响，可单独重做）：
     ATT_CAL_GYRO  只校陀螺，静止约 1 秒，车体姿态随意；
     ATT_CAL_ACC   只校加速度计，须摆成物理直立后静止约 1 秒。
   非法 Kind 直接返回，不改动现场 */
void Att_StartCalib(uint8_t Kind);

/* 角度转 0.1° 整数（用于显示与串口），32767 → 1799 即 179.9° */
int16_t Att_ToDeg10(int16_t Angle);

#endif
