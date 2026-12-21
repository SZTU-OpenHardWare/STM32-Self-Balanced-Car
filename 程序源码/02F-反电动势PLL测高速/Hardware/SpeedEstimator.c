#include "SpeedEstimator.h"
#include "Motor.h"
#include <math.h>

#define EP_PI			3.14159265f
#define EP_TWO_PI		6.28318531f
#define SPD_FILT_SHIFT	5				//HF+EMF 平滑系数，保持原 1ms 一阶滤波

/* 四分之一周期正弦表，Q15，索引 0..64 对应 0..90° */
static const int16_t kSinQuarter[65] =
{
	0, 804, 1608, 2410, 3212, 4011, 4808, 5602,
	6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
	12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
	18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
	23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
	27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
	30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
	32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
	32767
};

static SpeedEstimator_t SpeedEst[2];		//0=左轮，1=右轮
static uint8_t SenCnt[2];					//两段式切换确认计数

volatile int16_t EmfSpdL, EmfSpdR;			//2ms 平均 EMF 原始转速，输出轴 rpm
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的 EMF 转速，Q4
volatile int16_t HfEmfSpdL, HfEmfSpdR;		//HF+EMF 低速测速，输出轴 rpm
volatile int16_t PllSpdL, PllSpdR;			//EMF+PLL 高速测速，输出轴 rpm
volatile int16_t SenSpdL, SenSpdR;			//两段式选中的无感转速
volatile uint8_t SenModeL, SenModeR;		//0=HF+EMF，1=EMF+PLL
volatile uint8_t HfiEnL, HfiEnR;			//1=该轮允许 500Hz HFI

static int32_t SinQ15(uint8_t idx)
{
	uint8_t q = idx >> 6;
	uint8_t p = idx & 63;

	if (q == 0)		{return kSinQuarter[p];}
	if (q == 1)		{return kSinQuarter[64 - p];}
	if (q == 2)		{return -kSinQuarter[p];}
	return -kSinQuarter[64 - p];
}

/* 一阶滤波截止频率换算成 5kHz 采样下的 Q15 系数 */
static int32_t SpeedEstimator_CalcAlphaQ15(float cutoff_hz)
{
	float a;

	if (cutoff_hz < 1.0f)	{cutoff_hz = 1.0f;}
	if (cutoff_hz > 0.45f * EP_SAMPLE_HZ)	{cutoff_hz = 0.45f * EP_SAMPLE_HZ;}
	a = 1.0f - expf(-EP_TWO_PI * cutoff_hz / EP_SAMPLE_HZ);
	return (int32_t)(a * 32768.0f + 0.5f);
}

/* 按粗估的 6 次谐波频率同时设置 EMF 高通和低通截止 */
static void SpeedEstimator_SetFilterCutoffs(SpeedEstimator_t *est, float coarse_freq_hz)
{
	est->hp_alpha = SpeedEstimator_CalcAlphaQ15(EP_EMF_HPF_RATIO * coarse_freq_hz);
	est->lp_alpha = SpeedEstimator_CalcAlphaQ15(EP_EMF_LPF_RATIO * coarse_freq_hz);
}

/* 清 PLL 状态；不动 20kHz 瞬时 EMF 采样的历史 */
static void SpeedEstimator_ClearPll(SpeedEstimator_t *est)
{
	est->phase = 0;
	est->f_word = 0;
	est->f_int = 0.0f;
	est->f_est = 0.0f;
	est->f_out = 0.0f;
	est->phase_error = 0.0f;

	est->dc = 0;
	est->lp = 0;
	est->i1 = 0;
	est->i2 = 0;
	est->q1 = 0;
	est->q2 = 0;
	est->low_amp_count = 0;
	est->bad_freq_count = 0;
	est->f_coarse = 0.0f;
	est->coarse_rpm = 0.0f;
	est->seeded = 0;
	est->valid = 0;
	SpeedEstimator_SetFilterCutoffs(est, EP_EMF_HPF_HZ);	//未播种时固定截止（低通 1.5 倍）
}

static void SpeedEstimator_ClearSample(SpeedEstimator_t *est)
{
	est->emf_prev_act = 0;
	est->emf_prev_inv = 0;
	est->emf_sum = 0;
	est->emf_div = 0;
}

/* 输出轴 rpm -> 6 次换向谐波频率，只取幅值；返回 1=频率在合法范围内 */
static uint8_t SpeedEstimator_RpmToFreq(float rpm_out, float *f_out)
{
	float f;

	if (!(fabsf(rpm_out) > 0.0f))	{return 0;}
	f = fabsf(rpm_out) * EP_EVENTS_PER_REV * EP_GEAR_RATIO / 60.0f;
	if (f < EP_FREQ_MIN_HZ || f > EP_FREQ_MAX_HZ)	{return 0;}

	*f_out = f;
	return 1;
}

/* 用宏定义 R 的 EMF 粗估转速更新 PLL 滤波器 */
static void SpeedEstimator_SetCoarseRpm(SpeedEstimator_t *est, float rpm_out)
{
	float f;

	est->coarse_rpm = rpm_out;
	if (!SpeedEstimator_RpmToFreq(rpm_out, &f))	{return;}

	est->f_coarse = f;
	SpeedEstimator_SetFilterCutoffs(est, f);
}

/* 用反电动势粗估转速给 PLL 一个初始频率 */
static uint8_t SpeedEstimator_PllSeedRpm(SpeedEstimator_t *est, float rpm_out)
{
	float f;

	if (!SpeedEstimator_RpmToFreq(rpm_out, &f))	{return 0;}

	est->f_int = f;
	est->f_est = f;
	est->f_out = f;
	est->f_coarse = f;
	est->coarse_rpm = rpm_out;
	est->f_word = (uint32_t)(f * EP_PHASE_PER_HZ + 0.5f);
	est->phase = 0;
	est->i1 = 0;
	est->i2 = 0;
	est->q1 = 0;
	est->q2 = 0;
	est->low_amp_count = 0;
	est->bad_freq_count = 0;
	est->phase_error = 0.0f;
	est->valid = 0;
	est->seeded = 1;
	SpeedEstimator_SetFilterCutoffs(est, f);
	return 1;
}

/* 5kHz 正交下变频 + EMF 高通/低通 */
static void SpeedEstimator_PllSample(SpeedEstimator_t *est, int16_t emf_mv)
{
	int32_t e;
	int32_t eac;
	int32_t idx, s, c;
	int32_t mi, mq;

	e = (int32_t)emf_mv;
	est->dc += (((e - est->dc) * est->hp_alpha) + 16384) >> 15;
	eac = e - est->dc;

	/* EMF 低通：截止 = 1.5 × 粗估 6 次谐波频率，放在高通之后、混频之前 */
	est->lp += (((eac - est->lp) * est->lp_alpha) + 16384) >> 15;
	eac = est->lp;

	if (!est->seeded)	{return;}

	est->phase += est->f_word;
	idx = (int32_t)(est->phase >> 24) & 0xFF;
	s = SinQ15((uint8_t)idx);
	c = SinQ15((uint8_t)((idx + 64) & 0xFF));

	mi = (eac * c) >> 15;
	mq = -((eac * s) >> 15);

	est->i1 += (((mi - est->i1) * est->pd_alpha) + 2048) >> 12;
	est->i2 += (((est->i1 - est->i2) * est->pd_alpha) + 2048) >> 12;
	est->q1 += (((mq - est->q1) * est->pd_alpha) + 2048) >> 12;
	est->q2 += (((est->q1 - est->q2) * est->pd_alpha) + 2048) >> 12;
}

/* 每 2ms 的 PLL 环路更新 */
static void SpeedEstimator_PllLoopUpdate(SpeedEstimator_t *est)
{
	float e;
	float f_cmd;
	float f_nco;
	int32_t amp2;
	int32_t lock_amp2;

	if (!est->seeded)	{return;}

	e = atan2f((float)est->q2, (float)est->i2);
	est->phase_error = e;

	f_cmd = est->f_int + est->kp * e;
	if (f_cmd < EP_FREQ_MIN_HZ)		{f_cmd = EP_FREQ_MIN_HZ;}
	if (f_cmd > EP_FREQ_MAX_HZ)		{f_cmd = EP_FREQ_MAX_HZ;}
	est->f_est = f_cmd;
	/* HPF/LPF 截止由宏定义 R 的反电动势粗估频率更新，不用 f_est */

	/* 频率一致性保护：如果 PLL 跑到粗估 6 次谐波频率的窗口外，
	   连续确认后直接用粗估重新播种，避免锁到 3 次/12 次等谐波。
	   这也让快速加减速时 PLL 跟丢后能立即拉回正确的 6 次谐波。 */
	if (est->f_coarse > 0.0f && est->coarse_rpm != 0.0f)
	{
		if (est->f_est < EP_COARSE_GUARD_LO * est->f_coarse ||
		    est->f_est > EP_COARSE_GUARD_HI * est->f_coarse)
		{
			if (est->bad_freq_count < 255)	{est->bad_freq_count ++;}
			if (est->bad_freq_count >= EP_COARSE_GUARD_TICKS)
			{
				if (SpeedEstimator_PllSeedRpm(est, est->coarse_rpm))
				{
					return;
				}
				est->bad_freq_count = 0;
			}
		}
		else
		{
			est->bad_freq_count = 0;
		}
	}
	else
	{
		est->bad_freq_count = 0;
	}

	amp2 = est->i2 * est->i2 + est->q2 * est->q2;
	lock_amp2 = (int32_t)(EP_LOCK_AMP_MV * EP_LOCK_AMP_MV);
	if (amp2 > lock_amp2)
	{
		est->low_amp_count = 0;
		est->valid = 1;
		est->f_out = f_cmd;
	}
	else
	{
		est->valid = 0;
		if (est->low_amp_count < EP_LOST_TIMEOUT_TICKS)
		{
			est->low_amp_count ++;
		}
		if (est->low_amp_count >= EP_LOST_TIMEOUT_TICKS)
		{
			SpeedEstimator_ClearPll(est);
			return;
		}
	}

	est->f_int += est->ki * e * EP_LOOP_TS_S;
	if (est->f_int < EP_FREQ_MIN_HZ)	{est->f_int = EP_FREQ_MIN_HZ;}
	if (est->f_int > EP_FREQ_MAX_HZ)	{est->f_int = EP_FREQ_MAX_HZ;}

	f_nco = est->f_int + est->kp * e;
	if (f_nco < EP_FREQ_MIN_HZ)		{f_nco = EP_FREQ_MIN_HZ;}
	if (f_nco > EP_FREQ_MAX_HZ)		{f_nco = EP_FREQ_MAX_HZ;}
	est->f_word = (uint32_t)(f_nco * EP_PHASE_PER_HZ + 0.5f);
}

static float SpeedEstimator_PllGetOutputRpm(const SpeedEstimator_t *est)
{
	if (!est->seeded)	{return 0.0f;}
	return est->f_out * 60.0f / (EP_EVENTS_PER_REV * EP_GEAR_RATIO);
}

/* 2ms 平均 U/I + 指定 R 的反电动势转速计算 */
static int16_t SpeedEstimator_CalcRpm(uint8_t wheel, int16_t UmV, int16_t ImA, int16_t RaMohm)
{
	int32_t DropMv, Rpm, CeUv;

	if (RaMohm <= 0)
	{
		RaMohm = (wheel == 1) ? EMF_RA_MOHM_L : EMF_RA_MOHM_R;
	}
	CeUv = (wheel == 1) ? EMF_CE_UV_PER_RPM_L : EMF_CE_UV_PER_RPM_R;

	DropMv = (int32_t)ImA * (int32_t)RaMohm / 1000;
	Rpm    = ((int32_t)UmV - DropMv) * 1000 / (int32_t)CeUv;

	if (Rpm >  32767)	{Rpm =  32767;}
	if (Rpm < -32768)	{Rpm = -32768;}
	return (int16_t)Rpm;
}

/**
  * 函    数：20kHz 瞬时 EMF 采样（单轮）
  * 参    数：est       该轮 PLL 状态
  * 参    数：wheel     1=左轮，2=右轮
  * 参    数：Act       本拍 ADC 电流，mA
  * 参    数：PrevDuty  上一拍实际总 CCR
  * 返 回 值：无
  * 说    明：先做 100µs RC 逆滤波，再按 E = U - I·R_macro - L·di/dt 计算；
  *           每 4 点取平均，按 5kHz 送 PLL。算法与原 CurrentLoop 中完全一致。
  */
static void SpeedEstimator_SampleOne(SpeedEstimator_t *est, uint8_t wheel,
                                     int16_t Act, int16_t PrevDuty)
{
	int32_t RaMahm, Luh;
	int32_t num, inv, iAvgq4, diq4, dropL, lendL = 0, eL;

	if (wheel == 1)
	{
		RaMahm = EMF_RA_MOHM_L;
		Luh = EMF_L_UH_L;
	}
	else
	{
		RaMahm = EMF_RA_MOHM_R;
		Luh = EMF_L_UH_R;
	}

	num = (int32_t)Act * 256 - EMF_RC_A_Q8 * est->emf_prev_act;
	inv = (num * EMF_RC_INV_Q8 + 128) >> 8;
	iAvgq4 = (inv + est->emf_prev_inv) >> 5;
	diq4 = (inv - est->emf_prev_inv) >> 4;
	dropL = (RaMahm * iAvgq4) / 16000;

	#if EMF_PLL_L_COMP
	lendL = (Luh * diq4) / 800;
	#endif
	eL = ((int32_t)PrevDuty * 7) / 2 - dropL - lendL;

	est->emf_prev_act = Act;
	est->emf_prev_inv = inv;

	est->emf_sum += eL;
	est->emf_div ++;
	if (est->emf_div >= 4)
	{
		est->emf_div = 0;
		SpeedEstimator_PllSample(est, (int16_t)(est->emf_sum / 4));
		est->emf_sum = 0;
	}
}

/**
  * 函    数：HF+EMF 低速测速两段切换（单轮）
  * 参    数：EncSpd/HfSpd/PllSpd 编码器/HF+EMF/PLL 转速
  * 参    数：Mode/Cnt/Out          模式、确认计数、选中无感转速
  * 返 回 值：无
  */
static void SpeedEstimator_SenUpdateOne(int16_t EncSpd, int16_t HfSpd, int16_t PllSpd,
                                        volatile uint8_t *Mode, uint8_t *Cnt,
                                        volatile int16_t *Out)
{
	int32_t sw;
	uint8_t target;

	#if SEN_SWITCH_USE_ENCODER
	sw = (int32_t)EncSpd;
	#else
	sw = (int32_t)(*Out);
	#endif
	if (sw < 0)	{sw = -sw;}

	target = *Mode;
	if (sw > SEN_SWITCH_RPM)		{target = 1;}
	else if (sw < SEN_SWITCH_RPM)	{target = 0;}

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
  * 说    明：在开启电流环中断前调用。先算好 PLL 系数，再清所有状态。
  */
void SpeedEstimator_Init(void)
{
	uint8_t i;
	float omega_n;

	EmfSpdL = 0;
	EmfSpdR = 0;

	for (i = 0; i < 2; i ++)
	{
		SpeedEst[i].pd_alpha = (int32_t)((1.0f - expf(-EP_TWO_PI * EP_PD_LP_HZ
		                                                / EP_SAMPLE_HZ)) * 4096.0f + 0.5f);
		omega_n = EP_TWO_PI * EP_LOOP_FN_HZ;
		SpeedEst[i].kp = EP_LOOP_ZETA * omega_n / EP_PI;
		SpeedEst[i].ki = omega_n * omega_n / EP_TWO_PI;
	}

	SpeedEstimator_Reset();
	HfiEnL = 1;
	HfiEnR = 1;
}

/**
  * 函    数：进入/退出速度界面时清无感测速状态
  * 参    数：无
  * 返 回 值：无
  * 说    明：清 PLL 相位/频率/滤波器、HF+EMF 平滑值、两段式模式和确认计数。
  *           HF+EMF 平滑器锚到当前 EmfSpd，替代原 SpeedLoop_SetEnable 的锚点。
  */
void SpeedEstimator_Reset(void)
{
	uint8_t i;

	for (i = 0; i < 2; i ++)
	{
		SpeedEstimator_ClearPll(&SpeedEst[i]);
		SpeedEstimator_ClearSample(&SpeedEst[i]);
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

/* 电流环复位时清 20kHz EMF 采样的历史，不动 PLL 锁定状态 */
void SpeedEstimator_ResetSample(void)
{
	SpeedEstimator_ClearSample(&SpeedEst[0]);
	SpeedEstimator_ClearSample(&SpeedEst[1]);
}

/**
  * 函    数：每 20kHz 采样两轮瞬时 EMF
  * 参    数：ActL/ActR           本拍电流，mA
  * 参    数：PrevDutyL/PrevDutyR 上一拍实际总 CCR
  * 返 回 值：无
  */
void SpeedEstimator_SampleEmf(int16_t ActL, int16_t ActR,
                              int16_t PrevDutyL, int16_t PrevDutyR)
{
	SpeedEstimator_SampleOne(&SpeedEst[0], 1, ActL, PrevDutyL);
	SpeedEstimator_SampleOne(&SpeedEst[1], 2, ActR, PrevDutyR);
}

/**
  * 函    数：每 2ms 用新的平均 U/I 更新两轮无感测速
  * 参    数：UmVL/ImAL/RmL 左轮平均电压/电流/在线 R
  * 参    数：UmVR/ImAR/RmR 右轮平均电压/电流/在线 R
  * 返 回 值：无
  * 说    明：HF+EMF 低速段用在线 R（<=0 时回退宏）；PLL 粗估固定用宏 R，
  *           并同步更新 0.8×/1.5× 的 EMF 高通/低通截止。
  */
void SpeedEstimator_UpdateEmfWindow(int16_t UmVL, int16_t ImAL, int16_t RmL,
                                    int16_t UmVR, int16_t ImAR, int16_t RmR)
{
	int16_t coarseL, coarseR;

	EmfSpdL = SpeedEstimator_CalcRpm(1, UmVL, ImAL, RmL);
	EmfSpdR = SpeedEstimator_CalcRpm(2, UmVR, ImAR, RmR);

	coarseL = SpeedEstimator_CalcRpm(1, UmVL, ImAL, 0);
	coarseR = SpeedEstimator_CalcRpm(2, UmVR, ImAR, 0);

	SpeedEstimator_SetCoarseRpm(&SpeedEst[0], (float)coarseL);
	SpeedEstimator_SetCoarseRpm(&SpeedEst[1], (float)coarseR);
}

/**
  * 函    数：每 2ms 更新两轮 PLL 环路
  * 参    数：无
  * 返 回 值：无
  * 说    明：未播种时先用宏 R 粗估转速播种；再跑相位/频率环；最后把
  *           幅值换算成 rpm，并用粗估转速符号判方向，写入 PllSpdL/R。
  */
void SpeedEstimator_PllUpdate(void)
{
	uint8_t i;
	int32_t pr;
	int32_t p;
	float cr;

	for (i = 0; i < 2; i ++)
	{
		if (!SpeedEst[i].seeded)
		{
			cr = SpeedEst[i].coarse_rpm;
			pr = (int32_t)(cr < 0.0f ? -cr : cr);
			if (pr >= (int32_t)EP_SEED_MIN_RPM)
			{
				SpeedEstimator_PllSeedRpm(&SpeedEst[i], cr);
			}
		}

		SpeedEstimator_PllLoopUpdate(&SpeedEst[i]);

		p = (int32_t)(SpeedEstimator_PllGetOutputRpm(&SpeedEst[i]) + 0.5f);
		if (p < 0)		{p = 0;}
		if (p > 32767)	{p = 32767;}
		if (SpeedEst[i].coarse_rpm < 0.0f)	{p = -p;}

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
  * 参    数：EncL/EncR 编码器输出轴 rpm
  * 返 回 值：无
  * 说    明：阈值 200rpm，跨阈值连续 5 拍（约 50ms）才切换；两轮独立。
  *           PLL 模式对应轮关 500Hz HFI，HF+EMF 轮保留 HFI。
  */
void SpeedEstimator_Update10ms(int16_t EncL, int16_t EncR)
{
	int32_t HfL = (SpdFiltL + 8) >> 4;
	int32_t HfR = (SpdFiltR + 8) >> 4;

	HfEmfSpdL = (int16_t)HfL;
	HfEmfSpdR = (int16_t)HfR;

	SpeedEstimator_SenUpdateOne(EncL, HfEmfSpdL, PllSpdL,
	                             &SenModeL, &SenCnt[0], &SenSpdL);
	SpeedEstimator_SenUpdateOne(EncR, HfEmfSpdR, PllSpdR,
	                             &SenModeR, &SenCnt[1], &SenSpdR);

	HfiEnL = (SenModeL == 0) ? 1 : 0;
	HfiEnR = (SenModeR == 0) ? 1 : 0;
}
