#include "SpeedEstimator.h"

#define SPD_FILT_SHIFT	3				//HF+EMF 平滑系数：1/8，τ≈7ms（07F/07G 原 1ms 反馈动态）

static SpeedEstimator_t SpeedEst[2];		//0=左轮，1=右轮
static uint8_t SenCnt[2];					//两段式切换确认计数
static volatile uint8_t PllRun[2];			//1=该轮正在喂 20kHz EMF/PLL（见 PLL_RUN_RPM）
static uint8_t SpeedSide;					//下一拍要更新的轮：0=左轮，1=右轮

volatile int16_t EmfSpdL, EmfSpdR;			//2ms 平均 EMF 原始转速，输出轴 rpm
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的 EMF 转速，Q4
volatile int16_t HfEmfSpdL, HfEmfSpdR;		//HF+EMF 低速测速，输出轴 rpm
volatile int16_t PllSpdL, PllSpdR;			//EMF+PLL 高速测速，输出轴 rpm
volatile int16_t SenSpdL, SenSpdR;			//两段式选中的无感转速
volatile uint8_t SenModeL, SenModeR;		//0=HF+EMF，1=EMF+PLL
volatile uint8_t HfiEnL, HfiEnR;			//1=该轮允许 500Hz HFI

/**
  * 函    数：HF+EMF 低速测速两段切换（单轮）
  * 参    数：HfSpd/PllSpd            HF+EMF/PLL 转速
  * 参    数：PllValid              1=PLL 已播种且幅值有效
  * 参    数：Mode/Cnt/Out          模式、确认计数、选中无感转速
  * 返 回 值：无
  */
static void SpeedEstimator_SenUpdateOne(int16_t HfSpd, int16_t PllSpd,
                                        uint8_t PllValid,
                                        volatile uint8_t *Mode, uint8_t *Cnt,
                                        volatile int16_t *Out)
{
	int32_t sw, pllAbs;
	uint8_t target;

	target = *Mode;
	pllAbs = (int32_t)PllSpd;
	if (pllAbs < 0)	{pllAbs = -pllAbs;}
	if (*Mode == 0)
	{
		/* HF+EMF 段：用 HF+EMF 轮速判断，超过 220rpm 才切 PLL */
		sw = (int32_t)HfSpd;
		if (sw < 0)	{sw = -sw;}
		/* 只有 PLL 已有效锁定且 PllSpd 不低于回切阈值时才切入；
		   否则切入第一拍 SenSpd 可能是 0 或过低，等于给速度环一个假零速 */
		if (sw > SEN_SWITCH_RPM && PllValid &&
		    pllAbs >= (SEN_SWITCH_RPM - SEN_SWITCH_HYST_RPM))
		{
			target = 1;
		}
	}
	else
	{
		/* PLL 段：用 PLL 轮速判断，低于 200rpm 才切回 HF+EMF */
		sw = (int32_t)PllSpd;
		if (sw < 0)	{sw = -sw;}
		/* PLL 失锁/幅值无效时不能继续信任陈旧的 PLL 输出 */
		if (!PllValid || sw < (SEN_SWITCH_RPM - SEN_SWITCH_HYST_RPM))	{target = 0;}
	}

	if (target != *Mode)
	{
		if (*Cnt < 255)	{(*Cnt) ++;}
		if (*Cnt >= SEN_SWITCH_CONFIRM_TICKS)
		{
			*Mode = target;
			*Cnt = 0;
		}
	}
	else
	{
		*Cnt = 0;
	}

	/* PLL 段若本拍失锁/无效，先用 HF+EMF 顶住，避免 SenSpd 掉到 0；
	   模式本身仍按 5 拍确认后切回 HF，输出不会先出现假零速 */
	if (*Mode == 0)						{*Out = HfSpd;}
	else if (PllValid && pllAbs != 0)	{*Out = PllSpd;}
	else								{*Out = HfSpd;}
}

/**
  * 函    数：无感测速模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：在开启电流环中断前调用。先初始化两轮 MyEMFCalculator 的轮号
  *           和 MyPLL 的系数/状态，再清所有测速状态。
  */
void SpeedEstimator_Init(void)
{
	uint8_t i;

	EmfSpdL = 0;
	EmfSpdR = 0;

	for (i = 0; i < 2; i ++)
	{
		MyEMFCalculator_Init(&SpeedEst[i].emf, (uint8_t)(i + 1));
		MyPLL_Init(&SpeedEst[i].pll);
	}

	SpeedEstimator_Reset();
	HfiEnL = 1;
	HfiEnR = 1;
}

/**
  * 函    数：进入/退出速度界面时清无感测速状态
  * 参    数：无
  * 返 回 值：无
  * 说    明：清 PLL 相位/频率/滤波器、瞬时 EMF 采样历史、HF+EMF 平滑值、
  *           两段式模式和确认计数。HF+EMF 平滑器锚到当前 EmfSpd，
  *           替代原 SpeedLoop_SetEnable 的锚点。
  */
void SpeedEstimator_Reset(void)
{
	uint8_t i;

	for (i = 0; i < 2; i ++)
	{
		MyPLL_Clear(&SpeedEst[i].pll);
		MyEMFCalculator_ResetSample(&SpeedEst[i].emf);
		SenCnt[i] = 0;
		PllRun[i] = 0;
	}
	SpeedSide = 0;

	SpdFiltL = (int32_t)EmfSpdL << 4;
	SpdFiltR = (int32_t)EmfSpdR << 4;
	HfEmfSpdL = 0;
	HfEmfSpdR = 0;
	PllSpdL = 0;
	PllSpdR = 0;
	SenSpdL = 0;
	SenSpdR = 0;
	SenModeL = 0;
	SenModeR = 0;
	HfiEnL = 0;
	HfiEnR = 0;
}

/* 电流环复位时清 20kHz 瞬时 EMF 的采样历史，不动 PLL 锁定状态 */
void SpeedEstimator_ResetSample(void)
{
	MyEMFCalculator_ResetSample(&SpeedEst[0].emf);
	MyEMFCalculator_ResetSample(&SpeedEst[1].emf);
}

/**
  * 函    数：每 20kHz 采样两轮瞬时 EMF
  * 参    数：ActL/ActR           本拍电流，mA
  * 参    数：PrevDutyL/PrevDutyR 上一拍实际总 CCR
  * 返 回 值：无
  * 说    明：MyEMFCalculator 每拍算瞬时 EMF 并做 4 点平均；每逢凑满 4 点，
  *           把新的 5kHz 平均 EMF 送进 MyPLL_Sample()。
  */
void SpeedEstimator_SampleEmf(int16_t ActL, int16_t ActR,
                              int16_t PrevDutyL, int16_t PrevDutyR)
{
	int16_t emfL, emfR;

	if (PllRun[0] &&
	    MyEMFCalculator_Sample(&SpeedEst[0].emf, ActL, PrevDutyL, &emfL))
	{
		MyPLL_Sample(&SpeedEst[0].pll, emfL);
	}
	if (PllRun[1] &&
	    MyEMFCalculator_Sample(&SpeedEst[1].emf, ActR, PrevDutyR, &emfR))
	{
		MyPLL_Sample(&SpeedEst[1].pll, emfR);
	}
}

/**
  * 函    数：每 1ms 更新单侧轮的无感测速（左右交替）
  * 参    数：UmVL/ImAL/RmL 左轮平均电压/电流/在线 R
  * 参    数：UmVR/ImAR/RmR 右轮平均电压/电流/在线 R
  * 返 回 值：无
  * 说    明：每拍只处理一轮，下一拍处理另一轮，单轮更新周期仍为 2ms。
  *           先用在线 R（<=0 时回退宏）算 EmfSpd（HF 反馈/失锁回退）；
  *           该轮 PllRun=1 时再用宏 R 算 PLL 粗估，并立即跑一次该轮
  *           PLL 环更新 PllSpd。因此每次 ISR 最多调用 2 次
  *           MyEMFCalculator_CalcRpm（在线 R + 宏 R），纯 HF 时只调用 1 次。
  */
void SpeedEstimator_UpdateOneWheel(int16_t UmVL, int16_t ImAL, int16_t RmL,
                                   int16_t UmVR, int16_t ImAR, int16_t RmR)
{
	MyEMFCalculator_t *emf;
	MyPLL_t *pll;
	volatile int16_t *emfOut;
	volatile int16_t *pllOut;
	int16_t UmV, ImA, Rm, rpm;
	int32_t p;
	uint8_t side = SpeedSide;
	uint8_t run;

	if (side == 0)
	{
		emf = &SpeedEst[0].emf;
		pll = &SpeedEst[0].pll;
		emfOut = &EmfSpdL;
		pllOut = &PllSpdL;
		UmV = UmVL;
		ImA = ImAL;
		Rm  = RmL;
	}
	else
	{
		emf = &SpeedEst[1].emf;
		pll = &SpeedEst[1].pll;
		emfOut = &EmfSpdR;
		pllOut = &PllSpdR;
		UmV = UmVR;
		ImA = ImAR;
		Rm  = RmR;
	}
	SpeedSide ^= 1;

	rpm = MyEMFCalculator_CalcRpm(emf, UmV, ImA, Rm);
	*emfOut = rpm;

	/* PLL 没在运行时不需要粗估/PLL 环；该轮 PllSpd 清零 */
	run = PllRun[side];
	if (run)
	{
		rpm = MyEMFCalculator_CalcRpm(emf, UmV, ImA, 0);
		MyPLL_SetCoarseRpm(pll, (float)rpm);
		MyPLL_Update(pll);

		p = (int32_t)(MyPLL_GetOutputRpm(pll) + 0.5f);
		if (p < 0)		{p = 0;}
		if (p > 32767)	{p = 32767;}
		if (MyPLL_GetCoarseRpm(pll) < 0.0f)	{p = -p;}
		*pllOut = (int16_t)p;
	}
	else
	{
		*pllOut = 0;
	}
}

/* 每 1ms：HF+EMF 平滑，1/8 一阶低通，恢复 07F 的反馈动态 */
void SpeedEstimator_Tick1ms(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SPD_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SPD_FILT_SHIFT;
}

/**
  * 函    数：每 10ms 更新 HfEmfSpd 并做两段式切换
  * 返 回 值：无
 * 说    明：无编码器，HF+EMF 段用 HF+EMF 轮速判断、PLL 段用 PLL 轮速判断；
 *           HF+EMF >220rpm 进 PLL、PLL <200rpm 回 HF+EMF，跨阈值连续 5 拍
 *           （约 50ms）才切换；两轮独立。切 PLL 还要求 PLL 已锁定有效且
 *           PllSpd>=200rpm；PLL 失锁时输出先回退到 HF+EMF，不喂假零速。
  *           PLL 模式对应轮关 500Hz HFI，HF+EMF 轮保留 HFI。
  */
void SpeedEstimator_Update10ms(void)
{
	int32_t HfL = (SpdFiltL + 8) >> 4;
	int32_t HfR = (SpdFiltR + 8) >> 4;

	HfEmfSpdL = (int16_t)HfL;
	HfEmfSpdR = (int16_t)HfR;

	SpeedEstimator_SenUpdateOne(HfEmfSpdL, PllSpdL,
	                             MyPLL_IsValid(&SpeedEst[0].pll),
	                             &SenModeL, &SenCnt[0], &SenSpdL);
	SpeedEstimator_SenUpdateOne(HfEmfSpdR, PllSpdR,
	                             MyPLL_IsValid(&SpeedEst[1].pll),
	                             &SenModeR, &SenCnt[1], &SenSpdR);

	HfiEnL = (SenModeL == 0) ? 1 : 0;
	HfiEnR = (SenModeR == 0) ? 1 : 0;

	/* PLL 预启动门控：HF+EMF 轮先不跑瞬时 EMF/PLL，等速度接近切换点
	   再启动，给 PLL 留出锁定时间；低于门限且未进 PLL 段时停掉。 */
	{
		int32_t absL = (HfEmfSpdL < 0) ? -(int32_t)HfEmfSpdL : (int32_t)HfEmfSpdL;
		int32_t absR = (HfEmfSpdR < 0) ? -(int32_t)HfEmfSpdR : (int32_t)HfEmfSpdR;
		uint8_t wantL = (SenModeL != 0) ||
		                (absL >= (PllRun[0] ? (PLL_RUN_RPM - PLL_RUN_HYST_RPM)
		                                    : PLL_RUN_RPM));
		uint8_t wantR = (SenModeR != 0) ||
		                (absR >= (PllRun[1] ? (PLL_RUN_RPM - PLL_RUN_HYST_RPM)
		                                    : PLL_RUN_RPM));

		if (wantL && !PllRun[0])
		{
			MyPLL_Clear(&SpeedEst[0].pll);
			MyEMFCalculator_ResetSample(&SpeedEst[0].emf);
			PllSpdL = 0;
		}
		if (wantR && !PllRun[1])
		{
			MyPLL_Clear(&SpeedEst[1].pll);
			MyEMFCalculator_ResetSample(&SpeedEst[1].emf);
			PllSpdR = 0;
		}
		PllRun[0] = wantL;
		PllRun[1] = wantR;
	}
}
