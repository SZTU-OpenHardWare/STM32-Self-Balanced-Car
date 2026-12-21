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
  注意与参考工程（MPU6050 版，AccX/AccZ + GyroY）不同，照抄会把横滚当俯仰。 */
#define ATT_ACC_FWD_AXIS	1		/* 车头方向的加速度轴：Y（俯仰绕 X 轴，重力落在 Y-Z 平面） */
#define ATT_ACC_UP_AXIS		2		/* 竖直方向的加速度轴：Z（直立时竖直向上） */
#define ATT_GYRO_AXIS		0		/* 俯仰角速度对应的陀螺轴：X（绕 X 轴旋转即俯仰） */

#define ATT_ACC_FWD_SIGN	(-1)	/* 前向分量符号：AY 前倾为负，取负后前倾角为正 */
#define ATT_ACC_UP_SIGN		(+1)	/* 竖直分量符号：AZ 竖直向上为正，不翻 */
#define ATT_GYRO_SIGN		(+1)	/* 陀螺符号：必须与前向分量同号才能直接融合。
									   前倾时若 GX 为负，改成 (-1) */

/*---------------- 传感器刻度（与 LSM6DS3_Init 的量程一一对应） ----------------
  改量程时这三处必须同步改，否则角度会按比例错：
      加速度：LSM6DS3_XL_SENS_MG
      陀螺  ：LSM6DS3_G_SENS_MDPS
      本文件：ATT_ACC_1G_LSB / ATT_GYRO_MDPS */
#define ATT_ACC_1G_LSB		16393	/* ±2g / 0.061mg per LSB → 1000/0.061 = 16393 */
#define ATT_GYRO_MDPS		875		/* ±245dps / 8.75mdps per LSB → 8.75×100，单位 0.001dps */

/*---------------- 解算参数 ----------------*/
/* 采样周期，单位 us。必须与 TIM1 的中断周期一致（System/Timer.c 里 ARR=1000-1、PSC=72-1） */
#define ATT_DT_US			1000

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

/* 零偏校准采样点数：1kHz 下 1000 点 = 1 秒 */
#define ATT_CAL_SAMPLES		1000

/*---------------- 对外变量（ISR 写入、主循环读取） ----------------*/
extern volatile int16_t Att_Acc16;			/* 加速度计单次解算角 */
extern volatile int16_t Att_Gyro16;			/* 陀螺积分角 */
extern volatile int16_t Att_Pitch16;		/* 互补滤波融合角（对外主输出） */
extern volatile int16_t Att_GyroRaw;		/* 本拍俯仰轴角速度，已减零偏、已乘符号 */
extern volatile uint8_t Att_CalibFlag;		/* 1=正在校准，此时请保持车体静止 */
extern volatile uint16_t Att_CalibCnt;		/* 校准进度，0~ATT_CAL_SAMPLES */
extern volatile int16_t Att_Offset[3];		/* 零偏：[0]前向加速度 [1]竖直加速度 [2]陀螺 */

/*---------------- 接口 ----------------*/
void Att_Init(void);

/* 1kHz 调用（放在 TIM1 中断里）。Acc/Gyro 传 LSM6DS3_ReadAxes 的结果
   模块不直接碰 SPI，传感器与算法解耦，换 IMU 时只改上层读取 */
void Att_Update(const volatile int16_t *Acc, const volatile int16_t *Gyro);

/* 启动零偏校准：调用后需保持车体静止约 1 秒，完成后自动回到 0 度 */
void Att_StartCalib(void);

/* 角度转 0.1° 整数（用于显示与串口），32767 → 1799 即 179.9° */
int16_t Att_ToDeg10(int16_t Angle);

#endif
