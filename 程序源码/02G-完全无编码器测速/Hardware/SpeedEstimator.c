#include "SpeedEstimator.h"

#define SPD_FILT_SHIFT	5				//HF+EMF 平滑系数，保持原 1ms 一阶滤波

static SpeedEstimator_t SpeedEst[2];		//0=左轮，1=右轮
static uint8_t SenCnt[2];					//两段式切换确认计数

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
  * 参    数：Mode/Cnt/Out          模式、确认计数、选中无感转速
  * 返 回 值：无
  */
static void SpeedEstimator_SenUpdateOne(int16_t HfSpd, int16_t PllSpd,
                                        volatile uint8_t *Mode, uint8_t *Cnt,
                                        volatile int16_t *Out)
{
	int32_t sw;
	uint8_t target;

	/* 无编码器：用上一拍选中的无感转速判断阈值 */
	sw = (int32_t)(*Out);
	if (sw < 0)	{sw = -sw;}

	target = *Mode;
	if (*Mode == 0)
	{
		if (sw > SEN_SWITCH_RPM)	{target = 1;}
	}
	else
	{
		if (sw < (SEN_SWITCH_RPM - SEN_SWITCH_HYST_RPM))	{target = 0;}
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

	*Out = (*Mode) ? PllSpd : HfSpd;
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
	}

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

	if (MyEMFCalculator_Sample(&SpeedEst[0].emf, ActL, PrevDutyL, &emfL))
	{
		MyPLL_Sample(&SpeedEst[0].pll, emfL);
	}
	if (MyEMFCalculator_Sample(&SpeedEst[1].emf, ActR, PrevDutyR, &emfR))
	{
		MyPLL_Sample(&SpeedEst[1].pll, emfR);
	}
}

/**
  * 函    数：每 2ms 用新的平均 U/I 更新两轮无感测速
  * 参    数：UmVL/ImAL/RmL 左轮平均电压/电流/在线 R
  * 参    数：UmVR/ImAR/RmR 右轮平均电压/电流/在线 R
  * 返 回 值：无
  * 说    明：通过 MyEMFCalculator 用在线 R（<=0 时回退宏）算 HF+EMF 低速
  *           转速；PLL 粗估固定传 R=0 使用宏 R，并同步更新 EMF 高通/低通。
  */
void SpeedEstimator_UpdateEmfWindow(int16_t UmVL, int16_t ImAL, int16_t RmL,
                                    int16_t UmVR, int16_t ImAR, int16_t RmR)
{
	int16_t coarseL, coarseR;

	EmfSpdL = MyEMFCalculator_CalcRpm(&SpeedEst[0].emf, UmVL, ImAL, RmL);
	EmfSpdR = MyEMFCalculator_CalcRpm(&SpeedEst[1].emf, UmVR, ImAR, RmR);

	coarseL = MyEMFCalculator_CalcRpm(&SpeedEst[0].emf, UmVL, ImAL, 0);
	coarseR = MyEMFCalculator_CalcRpm(&SpeedEst[1].emf, UmVR, ImAR, 0);

	MyPLL_SetCoarseRpm(&SpeedEst[0].pll, (float)coarseL);
	MyPLL_SetCoarseRpm(&SpeedEst[1].pll, (float)coarseR);
}

/**
  * 函    数：每 2ms 更新两轮 PLL 环路
  * 参    数：无
  * 返 回 值：无
  * 说    明：MyPLL_Update() 在未播种时先用宏 R 粗估转速播种，再跑相位/频率环；
  *           最后把 PLL 有效频率换算成 rpm，并用粗估转速符号判方向，
  *           写入 PllSpdL/R。
  */
void SpeedEstimator_PllUpdate(void)
{
	uint8_t i;
	int32_t p;

	for (i = 0; i < 2; i ++)
	{
		MyPLL_Update(&SpeedEst[i].pll);

		p = (int32_t)(MyPLL_GetOutputRpm(&SpeedEst[i].pll) + 0.5f);
		if (p < 0)		{p = 0;}
		if (p > 32767)	{p = 32767;}
		if (MyPLL_GetCoarseRpm(&SpeedEst[i].pll) < 0.0f)	{p = -p;}

		if (i == 0)	{PllSpdL = (int16_t)p;}
		else		{PllSpdR = (int16_t)p;}
	}
}

/* 每 1ms：原 SpeedLoop_FilterTick 的 HF+EMF 平滑，保持原滤波系数 */
void SpeedEstimator_Tick1ms(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SPD_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SPD_FILT_SHIFT;
}

/**
  * 函    数：每 10ms 更新 HfEmfSpd 并做两段式切换
  * 返 回 值：无
  * 说    明：无编码器，阈值判断用上一拍 SenSpd；>200rpm 进 PLL、
  *           <180rpm 回 HF+EMF，跨阈值连续 5 拍（约 50ms）才切换；两轮独立。
  *           PLL 模式对应轮关 500Hz HFI，HF+EMF 轮保留 HFI。
  */
void SpeedEstimator_Update10ms(void)
{
	int32_t HfL = (SpdFiltL + 8) >> 4;
	int32_t HfR = (SpdFiltR + 8) >> 4;

	HfEmfSpdL = (int16_t)HfL;
	HfEmfSpdR = (int16_t)HfR;

	SpeedEstimator_SenUpdateOne(HfEmfSpdL, PllSpdL,
	                             &SenModeL, &SenCnt[0], &SenSpdL);
	SpeedEstimator_SenUpdateOne(HfEmfSpdR, PllSpdR,
	                             &SenModeR, &SenCnt[1], &SenSpdR);

	HfiEnL = (SenModeL == 0) ? 1 : 0;
	HfiEnR = (SenModeR == 0) ? 1 : 0;
}
