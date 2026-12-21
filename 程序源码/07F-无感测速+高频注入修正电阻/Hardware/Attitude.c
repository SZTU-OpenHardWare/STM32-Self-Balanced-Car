#include "stm32f10x.h"                  // Device header
#include "Attitude.h"
#include "MyMath.h"

/*==============================================================================
  俯仰角解算：加速度计 + 陀螺仪互补滤波（纯整数）

  数据流：
      LSM6DS3_ReadAxes()          2kHz（500us 一拍）
            │  Acc[3] / Gyro[3] 原始值
            ▼
      Att_FilterAxes()            2kHz，六轴各一阶低通 τ=2ms
            │  Att_AccFlt[3] / Att_GyroFlt[3]
            ▼
      Att_Update()                1kHz（2kHz 中断里 2 分频，取最新滤波结果）
            ├─ 减零偏、乘符号           → AccFwd / AccUp / GyroP
            ├─ 机械中值修正             → GyroP ÷ cos(θc)
            ├─ MyAtan2(AccFwd, AccUp)  → Att_Acc16      加速度计角
            ├─ 上一拍融合角 + 本拍增量  → Att_Gyro16     陀螺角
            └─ α 加权互补             → Att_Pitch16    融合角（主输出）

  机械中值 θc 的两处作用（数值见 Attitude.h 的 ATT_MECH_CENTER_LSB）：
      ① 零偏里只装"传感器自身零偏"，即校准时实测减掉该姿态的理论投影
         （AY 减 1g·sinθc、AZ 减 1g·cosθc）。于是物理直立处 Att_Acc16 仍读出
         +θc，而不是被归零 0——控制里再减 BAL_MECH_CENTER 才是 0 误差。
         旧写法把校准姿态整体归零，会让直立处留下 -θc 的固定角度误差。
      ② GX 要除 cos(θc)：传感器绕左右轴偏了 θc，测到的只是真俯仰角速度的
         余弦分量。3.4° 时只有 0.18%，但公式上要立住。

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
volatile int16_t Att_GyroRaw;		/* 本拍俯仰角速度，已减零偏、已乘符号 */
volatile int16_t Att_YawRaw;		/* 本拍偏航角速度（GZ），已减零偏，陀螺LSB，右转为负 */
volatile uint8_t Att_CalibFlag;		/* 1=正在校准 */
volatile uint16_t Att_CalibCnt;		/* 校准进度 */
volatile uint8_t Att_CalibKind;		/* 正在校哪一步：0=没校 / ATT_CAL_GYRO / ATT_CAL_ACC */
volatile int16_t Att_Offset[3];		/* 零偏：[0]前向加速度 [1]竖直加速度 [2]俯仰陀螺 */
volatile int16_t Att_OffsetYaw;		/* 偏航陀螺零偏，陀螺LSB */
volatile int16_t Att_AccFlt[3];		/* 低通后的加速度三轴 */
volatile int16_t Att_GyroFlt[3];	/* 低通后的陀螺三轴 */

/*---------------- 模块内部状态 ----------------*/
static int32_t Att_Merged1000x;		/* 融合角的 1000 倍精度累加器 */
static uint8_t Att_GyroInited;		/* 0=还没锚定，下一拍用加速度计角起步 */
static int32_t Att_CalSum[3];		/* 校准累加和 */
static int32_t Att_CalSumYaw;		/* 偏航陀螺校准累加和 */
static uint16_t Att_CalCnt;			/* 校准已累加拍数 */
static int32_t Att_LpfQ[6];			/* 六轴低通状态，Q6（放大64倍保精度） */
static uint8_t Att_LpfInited;		/* 0=滤波器还没预置，首次用原始值起步 */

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
	Att_YawRaw = 0;
	Att_CalibFlag = 0;
	Att_CalibKind = ATT_CAL_NONE;
	Att_CalibCnt = 0;

	Att_Offset[0] = 0;
	Att_Offset[1] = 0;
	Att_Offset[2] = 0;
	Att_OffsetYaw = 0;

	Att_Merged1000x = 0;
	Att_GyroInited = 0;

	Att_CalSum[0] = 0;
	Att_CalSum[1] = 0;
	Att_CalSum[2] = 0;
	Att_CalSumYaw = 0;
	Att_CalCnt = 0;

	Att_AccFlt[0] = 0;
	Att_AccFlt[1] = 0;
	Att_AccFlt[2] = 0;
	Att_GyroFlt[0] = 0;
	Att_GyroFlt[1] = 0;
	Att_GyroFlt[2] = 0;

	Att_LpfQ[0] = 0;
	Att_LpfQ[1] = 0;
	Att_LpfQ[2] = 0;
	Att_LpfQ[3] = 0;
	Att_LpfQ[4] = 0;
	Att_LpfQ[5] = 0;
	Att_LpfInited = 0;
}

/**
  * 函    数：单轴一阶低通，一拍
  * 参    数：In    本拍输入（原始值）
  * 参    数：Out   输出（滤波后）
  * 参    数：State 该轴的状态量，Q6
  * 返 回 值：无
  * 说    明：y += (x - y)·α，α 用 51/256 代替，右移代替除法。
  *           差值最大 2×32767×64 ≈ 4.2e6，乘 51 后约 2.1e8，int32 够用
  */
static void Att_LpfTick(const volatile int16_t *In, volatile int16_t *Out, int32_t *State)
{
	int32_t Diff = ((int32_t)(*In) << ATT_LPF_STATE_SHIFT) - *State;

	*State += (Diff * ATT_LPF_ALPHA_NUM) >> 8;			//8 = log2(ATT_LPF_ALPHA_DEN)
	*Out = (int16_t)(*State >> ATT_LPF_STATE_SHIFT);
}

/**
  * 函    数：IMU 六轴一阶低通，2kHz 调用
  * 参    数：Acc  加速度三轴原始值
  * 参    数：Gyro 陀螺三轴原始值
  * 返 回 值：无
  * 说    明：时间常数 2ms，对应 α≈0.199。首次调用把状态预置成本拍原始值，
  *           这样上电第一帧输出就等于原始值，没有从 0 爬升的过渡过程
  */
void Att_FilterAxes(const volatile int16_t *Acc, const volatile int16_t *Gyro)
{
	uint8_t i;

	if (!Att_LpfInited)
	{
		for (i = 0; i < 3; i ++)
		{
			Att_LpfQ[i]     = (int32_t)Acc[i]  << ATT_LPF_STATE_SHIFT;
			Att_LpfQ[i + 3] = (int32_t)Gyro[i] << ATT_LPF_STATE_SHIFT;
			Att_AccFlt[i]   = Acc[i];
			Att_GyroFlt[i]  = Gyro[i];
		}
		Att_LpfInited = 1;
		return;
	}

	for (i = 0; i < 3; i ++)
	{
		Att_LpfTick(&Acc[i],  &Att_AccFlt[i],  &Att_LpfQ[i]);
		Att_LpfTick(&Gyro[i], &Att_GyroFlt[i], &Att_LpfQ[i + 3]);
	}
}

/**
  * 函    数：启动零偏校准（分两步：陀螺 / 加速度计）
  * 参    数：Kind  ATT_CAL_GYRO=只校陀螺；ATT_CAL_ACC=只校加速度计
  * 返 回 值：无
  * 说    明：调用后保持车体静止约 1 秒（ATT_CAL_SAMPLES / 1kHz）。
  *           陀螺一步与姿态无关，静止不转即可（校准期间继续解算，界面能看到实时角）；
  *           加速度计一步必须把车摆成"物理直立、与机械中值一致"的姿态，
  *           装进 Att_Offset[] 的是传感器自身零偏，机械中值的投影留在读数里。
  *           （07D/7E 还同时校偏航陀螺 GZ，所以车身也不能有绕竖直轴的转动）
  *           两步各写各的分量、互不清零：第二段不会清掉第一段的结果。
  */
void Att_StartCalib(uint8_t Kind)
{
	if (Kind != ATT_CAL_GYRO && Kind != ATT_CAL_ACC)	{return;}	/*非法参数：保持现场不动*/

	Att_CalSum[0] = 0;
	Att_CalSum[1] = 0;
	Att_CalSum[2] = 0;
	Att_CalSumYaw = 0;
	Att_CalCnt = 0;
	Att_CalibCnt = 0;
	Att_CalibKind = Kind;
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
	int32_t Yaw32;
	int32_t Inc1000x;
	int32_t Gyro1000x;
	int32_t Omega01;
	static int32_t Fwd32Abs;
	static int32_t FwdAbsWindow[50]={0};
	static int32_t FwdAbsWindowIdx=0;
	static int32_t FwdAbsSlidingAvg=0;//最近的平均加速度
	static int32_t FwdAbsDrift;//当前加速度减去最近的平均加速度取绝对值，可以体现冲击大小
	int32_t Alpha;
	int32_t Merged;
	/*---------------- ① 零偏校准累加（分两步：陀螺 / 加速度计） ----------------*/
	/*校准期间仍继续解算（界面能看到实时角），只是零偏还没更新；
	  校准完成后 Att_GyroInited 清零，下一拍用加速度计角重新锚定，
	  避免用旧零偏积分出来的角度残留。
	  两步只累加、只写自己那一路偏移，互不影响*/
	if (Att_CalibFlag)
	{
		if (Att_CalibKind == ATT_CAL_GYRO)
		{
			/*第一步：陀螺零偏。静止不转即可，与车体姿态无关*/
			Att_CalSum[2] += Gyro[ATT_GYRO_AXIS];
			Att_CalSumYaw  += Gyro[ATT_GYRO_YAW_AXIS];		//偏航陀螺零偏，要求车体静止不转
		}
		else
		{
			/*第二步：加速度计零偏。只累加"实测 − 该姿态理论值"，得到传感器自身的零偏；
			  机械中值的投影（AY=1g·sinθc、AZ=1g·cosθc）留在读数里，由控制层减掉*/
			Att_CalSum[0] += (int32_t)Acc[ATT_ACC_FWD_AXIS] - ATT_ACC_FWD_AT_CTR;
			Att_CalSum[1] += (int32_t)Acc[ATT_ACC_UP_AXIS]  - ATT_ACC_UP_AT_CTR;
		}
		Att_CalCnt ++;
		Att_CalibCnt = Att_CalCnt;

		if (Att_CalCnt >= ATT_CAL_SAMPLES)
		{
			if (Att_CalibKind == ATT_CAL_GYRO)
			{
				Att_Offset[2] = (int16_t)(Att_CalSum[2] / ATT_CAL_SAMPLES);
				Att_OffsetYaw = (int16_t)(Att_CalSumYaw  / ATT_CAL_SAMPLES);
			}
			else
			{
				Att_Offset[0] = (int16_t)(Att_CalSum[0] / ATT_CAL_SAMPLES);
				Att_Offset[1] = (int16_t)(Att_CalSum[1] / ATT_CAL_SAMPLES);
			}

			Att_CalSum[0] = 0;
			Att_CalSum[1] = 0;
			Att_CalSum[2] = 0;
			Att_CalSumYaw = 0;
			Att_CalCnt = 0;
			Att_CalibCnt = 0;
			Att_CalibFlag = 0;
			Att_CalibKind = ATT_CAL_NONE;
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

	/*机械中值修正：GX 只测到 cos(θc) 的真俯仰角速度，除回来（1/cos=1.001765）。
	  放在限幅之前做——32767 再乘 1.0018 会溢出成负数*/
	Gyro32 = (Gyro32 * ATT_GYRO_CTR_Q12) >> 12;
	Gyro32 = MyClamp(Gyro32, 32767);

	Att_GyroRaw = (int16_t)Gyro32;

	/*偏航角速度：只减零偏，不做机械中值增益修正，也不乘符号。
	  本板安装倾角 θc 只有 3.4°，GZ 的 cos(θc)=0.998 误差 0.18%，对转向环
	  可以忽略；符号交给控制层的 BAL_YAW_SIGN，姿态层保持"原始 GZ 符号"，
	  这样 OLED 原始值页看到的 GZ 与本变量一致，便于现场核对轴向*/
	Yaw32 = (int32_t)Gyro[ATT_GYRO_YAW_AXIS] - Att_OffsetYaw;
	Yaw32 = MyClamp(Yaw32, 32767);
	Att_YawRaw = (int16_t)Yaw32;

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
	/*压制加速度计的振动和冲击*/
	Fwd32Abs=Fwd32>0?Fwd32:-Fwd32;
	FwdAbsWindow[FwdAbsWindowIdx]=Fwd32Abs;
	FwdAbsWindowIdx++;
	if(FwdAbsWindowIdx>49){
	    FwdAbsWindowIdx=0;
	}
	for(uint8_t i=0;i<50;i++){
		FwdAbsSlidingAvg+=FwdAbsWindow[i];
	}
	FwdAbsSlidingAvg/=50;//计算当前拍的水平加速度滑动平均值
	FwdAbsDrift=Fwd32Abs-FwdAbsSlidingAvg>0?Fwd32Abs-FwdAbsSlidingAvg:FwdAbsSlidingAvg-Fwd32Abs;
	Omega01 = ((Gyro32 < 0) ? -Gyro32 : Gyro32) * ATT_GYRO_MDPS / 10000;
	Alpha = (ATT_ALPHA_BASE * 1000) / (1000 + 5*FwdAbsDrift);
	if (Alpha < 1)	{Alpha = 1;}						/*极端加速度下也保留一丝修正能力*/
    FwdAbsSlidingAvg=0;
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
