#include "stm32f10x.h"                  // Device header
#include "Attitude.h"
#include "MyMath.h"

/*==============================================================================
  俯仰角解算：加速度计 + 陀螺仪互补滤波（纯整数）

  数据流（每 1ms 一次）：
      LSM6DS3_ReadAxes()
            │  Acc[3] / Gyro[3]
            ▼
      Att_Update()
            ├─ 减零偏、乘符号           → AccFwd / AccUp / GyroP
            ├─ MyAtan2(AccFwd, AccUp)  → Att_Acc16      加速度计角
            ├─ 上一拍融合角 + 本拍增量  → Att_Gyro16     陀螺角
            └─ α 加权互补             → Att_Pitch16    融合角（主输出）

  为什么陀螺积分要用"上一拍融合角做锚点"而不是自己累加：
      自己累加会把每一拍的整数截断误差、零偏残余一起攒起来，
      几分钟就漂走；用融合角做锚点相当于每拍都被加速度计拉回一次，
      截断误差不累积，零偏残余只体现为稳态误差而不是无界漂移。
      这与参考工程 PitchAngle_gyro16_10x 的写法是同一个思路。
==============================================================================*/

/*---------------- 对外变量 ----------------*/
volatile int16_t Att_Acc16;			/* 加速度计单次解算角 */
volatile int16_t Att_Gyro16;		/* 陀螺积分角 */
volatile int16_t Att_Pitch16;		/* 融合角，对外主输出 */
volatile int16_t Att_GyroRaw;		/* 本拍角速度，已减零偏、已乘符号 */
volatile uint8_t Att_CalibFlag;		/* 1=正在校准 */
volatile uint16_t Att_CalibCnt;		/* 校准进度 */
volatile int16_t Att_Offset[3];		/* 零偏：[0]前向加速度 [1]竖直加速度 [2]陀螺 */

/*---------------- 模块内部状态 ----------------*/
static int32_t Att_Merged1000x;		/* 融合角的 1000 倍精度累加器 */
static uint8_t Att_GyroInited;		/* 0=还没锚定，下一拍用加速度计角起步 */
static int32_t Att_CalSum[3];		/* 校准累加和 */
static uint16_t Att_CalCnt;			/* 校准已累加拍数 */

/**
  * 函    数：俯仰角解算模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：必须在 LSM6DS3_Init 之后、TIM1 中断使能之前调用
  */
void Att_Init(void)
{
	Att_Acc16 = 0;
	Att_Gyro16 = 0;
	Att_Pitch16 = 0;
	Att_GyroRaw = 0;
	Att_CalibFlag = 0;
	Att_CalibCnt = 0;

	Att_Offset[0] = 0;
	Att_Offset[1] = 0;
	Att_Offset[2] = 0;

	Att_Merged1000x = 0;
	Att_GyroInited = 0;

	Att_CalSum[0] = 0;
	Att_CalSum[1] = 0;
	Att_CalSum[2] = 0;
	Att_CalCnt = 0;
}

/**
  * 函    数：启动零偏校准
  * 参    数：无
  * 返 回 值：无
  * 说    明：调用后保持车体静止约 1 秒（ATT_CAL_SAMPLES / 1kHz）。
  *           校准的是"当前姿态下各轴读数相对理想值的偏差"：
  *             前向加速度 → 归零
  *             竖直加速度 → 归一到 1g（ATT_ACC_1G_LSB）
  *             陀螺       → 归零
  *           因此校准完成后，当前姿态就是 0°，请把车放在水平面上校准。
  */
void Att_StartCalib(void)
{
	Att_CalSum[0] = 0;
	Att_CalSum[1] = 0;
	Att_CalSum[2] = 0;
	Att_CalCnt = 0;
	Att_CalibCnt = 0;
	Att_CalibFlag = 1;
}

/**
  * 函    数：俯仰角解算，1kHz 调用
  * 参    数：Acc  加速度三轴原始值（LSM6DS3_ReadAxes 的第一个参数）
  * 参    数：Gyro 陀螺三轴原始值（LSM6DS3_ReadAxes 的第二个参数）
  * 返 回 值：无
  * 注意事项：本函数在 TIM1 中断里执行，耗时约 8~10us（不含 SPI 读取），
  *           不做任何阻塞操作，也不调用 printf
  */
void Att_Update(const volatile int16_t *Acc, const volatile int16_t *Gyro)
{
	int32_t Fwd32;
	int32_t Up32;
	int32_t Gyro32;
	int32_t Inc1000x;
	int32_t Gyro1000x;
	int32_t Omega01;
	int32_t Alpha;
	int32_t Merged;

	/*---------------- ① 零偏校准累加 ----------------*/
	/*校准期间仍继续解算（界面能看到实时角），只是零偏还没更新；
	  校准完成后 Att_GyroInited 清零，下一拍用加速度计角重新锚定，
	  避免用旧零偏积分出来的角度残留*/
	if (Att_CalibFlag)
	{
		Att_CalSum[0] += Acc[ATT_ACC_FWD_AXIS];
		Att_CalSum[1] += (int32_t)Acc[ATT_ACC_UP_AXIS] - ATT_ACC_1G_LSB;
		Att_CalSum[2] += Gyro[ATT_GYRO_AXIS];
		Att_CalCnt ++;
		Att_CalibCnt = Att_CalCnt;

		if (Att_CalCnt >= ATT_CAL_SAMPLES)
		{
			Att_Offset[0] = (int16_t)(Att_CalSum[0] / ATT_CAL_SAMPLES);
			Att_Offset[1] = (int16_t)(Att_CalSum[1] / ATT_CAL_SAMPLES);
			Att_Offset[2] = (int16_t)(Att_CalSum[2] / ATT_CAL_SAMPLES);

			Att_CalSum[0] = 0;
			Att_CalSum[1] = 0;
			Att_CalSum[2] = 0;
			Att_CalCnt = 0;
			Att_CalibCnt = 0;
			Att_CalibFlag = 0;
			Att_GyroInited = 0;
		}
	}

	/*---------------- ② 减零偏、乘符号 ----------------*/
	/*用 int32 中转再限幅：accUp - offset 在极端姿态下会超出 int16
	  （例如竖直轴读数接近满量程、零偏又是负的），直接相减会翻转符号*/
	Fwd32 = (int32_t)ATT_ACC_FWD_SIGN * ((int32_t)Acc[ATT_ACC_FWD_AXIS] - Att_Offset[0]);
	Up32  = (int32_t)ATT_ACC_UP_SIGN  * ((int32_t)Acc[ATT_ACC_UP_AXIS]  - Att_Offset[1]);
	Gyro32 = (int32_t)ATT_GYRO_SIGN   * ((int32_t)Gyro[ATT_GYRO_AXIS]   - Att_Offset[2]);

	Fwd32  = MyClamp(Fwd32, 32767);
	Up32   = MyClamp(Up32, 32767);
	Gyro32 = MyClamp(Gyro32, 32767);
	Att_GyroRaw = (int16_t)Gyro32;

	/*---------------- ③ 加速度计角度 ----------------*/
	/*atan2 只看两个分量的比例，与量程无关，所以 2g 和 16g 档都能直接用*/
	Att_Acc16 = MyAtan2((int16_t)Fwd32, (int16_t)Up32);

	/*---------------- ④ 陀螺角：上一拍融合角 + 本拍增量 ----------------*/
	if (!Att_GyroInited)
	{
		/*首次上电或刚校准完：用加速度计角做起点，避免从 0 度硬跳*/
		Att_Merged1000x = (int32_t)Att_Acc16 * 1000;
		Att_GyroInited = 1;
	}

	Inc1000x = (Gyro32 * ATT_GYRO_INC_NUM) / ATT_GYRO_INC_DEN;

	Gyro1000x = Att_Merged1000x + Inc1000x;
	Gyro1000x = MyClamp(Gyro1000x, 32767000);			/*±32767° 的 1000 倍，防积分跑飞*/
	Att_Gyro16 = (int16_t)(Gyro1000x / 1000);

	/*---------------- ⑤ 自适应权重 ----------------*/
	/*角速度换算成 0.1°/s 单位：GyroRaw × 8.75mdps = GyroRaw × 0.0875 (0.1dps)
	  静止时 ω=0，α=ATT_ALPHA_BASE（3%）；
	  100°/s 时 α≈11（1.1%），加速度计的振动和冲击基本被压掉*/
	Omega01 = ((Gyro32 < 0) ? -Gyro32 : Gyro32) * ATT_GYRO_MDPS / 10000;
	Alpha = (ATT_ALPHA_BASE * 1000) / (1000 + Omega01);
	if (Alpha < 1)	{Alpha = 1;}						/*极端角速度下也保留一丝修正能力*/

	/*---------------- ⑥ 互补滤波 ----------------*/
	/*Acc16 / Gyro16 是 16 位角度单位，乘以 0~1000 的权重后变成 1000 倍精度，
	  所以结果除以 1000 才是 16 位角度单位*/
	Merged = Alpha * (int32_t)Att_Acc16 + (1000 - Alpha) * (int32_t)Att_Gyro16;
	Merged = MyClamp(Merged, 32767000);

	Att_Merged1000x = Merged;
	Att_Pitch16 = (int16_t)(Merged / 1000);
}

/**
  * 函    数：角度转 0.1° 整数
  * 参    数：Angle 16 位定点角度（-32768~32767 ↔ -180~180°）
  * 返 回 值：0.1° 为单位的整数，32767 → 1799（即 179.9°）
  * 说    明：用 int32 中转，32767×1800 = 5.9e7，不会溢出
  */
int16_t Att_ToDeg10(int16_t Angle)
{
	return (int16_t)(((int32_t)Angle * 1800) / 32768);
}
