#include "MyPLL.h"
#include "MyPLL_AlphaTable.h"
#include <math.h>

#define EP_PI			3.14159265f
#define EP_TWO_PI		6.28318531f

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

static int32_t MyPLL_SinQ15(uint8_t idx)
{
	uint8_t q = idx >> 6;
	uint8_t p = idx & 63;

	if (q == 0)		{return kSinQuarter[p];}
	if (q == 1)		{return kSinQuarter[64 - p];}
	if (q == 2)		{return -kSinQuarter[p];}
	return -kSinQuarter[64 - p];
}

/* 12 级 CORDIC atan2，输入 I/Q（mV），输出 Q12 弧度。
   原来每 2ms 调用 atan2f，Cortex-M3 没有 FPU，是一次较长的软浮点运算；
   这里改成纯整数 CORDIC，鉴相增益与 atan2f 相同，实测误差约 0.05°。 */
static int32_t MyPLL_Atan2Q12(int32_t y, int32_t x)
{
	static const int16_t kAtanQ12[12] =
	{
		3217, 1899, 1003, 509, 256, 128,
		64, 32, 16, 8, 4, 2
	};
	/* 先左移 8 位再做迭代，避免小信号时移位截断导致鉴相误差变大；
	   实际 I/Q 幅值在 ±30V 以内，左移后仍远小于 int32 上限。 */
	int32_t ax = ((x < 0) ? -x : x) << 8;
	int32_t ay = ((y < 0) ? -y : y) << 8;
	int32_t ang = 0;
	int32_t t;
	uint8_t i;

	if (ax == 0 && ay == 0)	{return 0;}

	for (i = 0; i < 12; i ++)
	{
		if (ay > 0)
		{
			t = ax + (ay >> i);
			ay = ay - (ax >> i);
			ax = t;
			ang += kAtanQ12[i];
		}
		else if (ay < 0)
		{
			t = ax - (ay >> i);
			ay = ay + (ax >> i);
			ax = t;
			ang -= kAtanQ12[i];
		}
	}

	/* CORDIC 在 |x|,|y| 第一象限给出 atan(|y|/|x|)，再按原始象限还原 */
	if (x < 0)
	{
		if (y >= 0)	{ang = 12868 - ang;}		// pi - atan
		else		{ang = ang - 12868;}		// -(pi - atan)
	}
	else if (y < 0)
	{
		ang = -ang;
	}

	return ang;
}

/* 一阶滤波截止频率换算成 5kHz 采样下的 Q15 系数 */
static int32_t MyPLL_CalcAlphaQ15(float cutoff_hz)
{
	int32_t idx;

	if (cutoff_hz < 1.0f)	{cutoff_hz = 1.0f;}
	if (cutoff_hz > 0.45f * EP_SAMPLE_HZ)	{cutoff_hz = 0.45f * EP_SAMPLE_HZ;}

	/* 查 2Hz 步长的 Q15 表；四舍五入到最近的 2Hz。
	   这样 MyPLL_SetCoarseRpm/Clear/Seed 里不再调用 expf，
	   TIM1 2ms 中断中彻底没有软浮点数学库调用。 */
	idx = (int32_t)(cutoff_hz * 0.5f + 0.5f);
	if (idx < 0)		{idx = 0;}
	if (idx > 1125)		{idx = 1125;}
	return kMyPLLAlphaQ15[idx];
}

/* 按粗估的 6 次谐波频率同时设置 EMF 高通和低通截止 */
static void MyPLL_SetFilterCutoffs(MyPLL_t *pll, float coarse_freq_hz)
{
	pll->hp_alpha = MyPLL_CalcAlphaQ15(EP_EMF_HPF_RATIO * coarse_freq_hz);
	pll->lp_alpha = MyPLL_CalcAlphaQ15(EP_EMF_LPF_RATIO * coarse_freq_hz);
}

/* 输出轴 rpm -> 6 次换向谐波频率，只取幅值；返回 1=频率在合法范围内 */
static uint8_t MyPLL_RpmToFreq(float rpm_out, float *f_out)
{
	float f;

	if (!(fabsf(rpm_out) > 0.0f))	{return 0;}
	f = fabsf(rpm_out) * EP_EVENTS_PER_REV * EP_GEAR_RATIO / 60.0f;
	if (f < EP_FREQ_MIN_HZ || f > EP_FREQ_MAX_HZ)	{return 0;}

	*f_out = f;
	return 1;
}

/**
  * 函    数：PLL 系数初始化
  * 参    数：pll 该轮 PLL 状态
  * 返 回 值：无
  * 说    明：先算好 I/Q 低通、PI 系数，再清一次状态。
  */
void MyPLL_Init(MyPLL_t *pll)
{
	float omega_n;

	if (pll == 0)	{return;}

	pll->pd_alpha = (int32_t)((1.0f - expf(-EP_TWO_PI * EP_PD_LP_HZ
	                                       / EP_SAMPLE_HZ)) * 4096.0f + 0.5f);
	omega_n = EP_TWO_PI * EP_LOOP_FN_HZ;
	pll->kp = EP_LOOP_ZETA * omega_n / EP_PI;
	pll->ki = omega_n * omega_n / EP_TWO_PI;

	MyPLL_Clear(pll);
}

/**
  * 函    数：清 PLL 相位/频率/滤波器状态
  * 参    数：pll 该轮 PLL 状态
  * 返 回 值：无
  * 说    明：不动 kp/ki/pd_alpha，不动 20kHz 瞬时 EMF 采样历史。
  */
void MyPLL_Clear(MyPLL_t *pll)
{
	if (pll == 0)	{return;}

	pll->phase = 0;
	pll->f_word = 0;
	pll->f_int = 0.0f;
	pll->f_est = 0.0f;
	pll->f_out = 0.0f;
	pll->phase_error = 0.0f;

	pll->dc = 0;
	pll->lp = 0;
	pll->i1 = 0;
	pll->i2 = 0;
	pll->q1 = 0;
	pll->q2 = 0;
	pll->low_amp_count = 0;
	pll->bad_freq_count = 0;
	pll->f_coarse = 0.0f;
	pll->coarse_rpm = 0.0f;
	pll->seeded = 0;
	pll->valid = 0;
	MyPLL_SetFilterCutoffs(pll, EP_EMF_HPF_HZ);	//未播种时固定截止（低通 1.5 倍）
	pll->f_cutoff = 0.0f;						//下一次合法粗估到来时立即重算截止
}

/**
  * 函    数：用宏定义 R 的 EMF 粗估转速更新 PLL 滤波器
  * 参    数：pll     该轮 PLL 状态
  * 参    数：rpm_out 粗估输出轴转速，rpm，带方向
  * 返 回 值：无
  * 说    明：同时记录粗估转速（用于播种/判方向）和粗估 6 次谐波频率。
  */
void MyPLL_SetCoarseRpm(MyPLL_t *pll, float rpm_out)
{
	float f;

	if (pll == 0)	{return;}

	pll->coarse_rpm = rpm_out;
	if (!MyPLL_RpmToFreq(rpm_out, &f))	{return;}

	pll->f_coarse = f;
	/* HPF/LPF 截止由粗估频率决定，但没必要每 2ms 都跑两次 expf。
	   粗估频率变化小于 4% 时沿用上次系数；截止跟随速度的更新率
	   约 10~20ms 一次，仍远快于 50ms 速度环。 */
	if (pll->f_cutoff > 0.0f &&
	    f > pll->f_cutoff * 0.96f && f < pll->f_cutoff * 1.04f)
	{
		return;
	}

	pll->f_cutoff = f;
	MyPLL_SetFilterCutoffs(pll, f);
}

/**
  * 函    数：用宏定义 R 的 EMF 粗估转速给 PLL 播种
  * 参    数：pll     该轮 PLL 状态
  * 参    数：rpm_out 粗估输出轴转速，rpm，带方向
  * 返 回 值：1=播种成功，0=频率超出范围
  */
uint8_t MyPLL_SeedRpm(MyPLL_t *pll, float rpm_out)
{
	float f;

	if (pll == 0)	{return 0;}
	if (!MyPLL_RpmToFreq(rpm_out, &f))	{return 0;}

	pll->f_int = f;
	pll->f_est = f;
	pll->f_out = f;
	pll->f_coarse = f;
	pll->coarse_rpm = rpm_out;
	pll->f_word = (uint32_t)(f * EP_PHASE_PER_HZ + 0.5f);
	pll->phase = 0;
	pll->i1 = 0;
	pll->i2 = 0;
	pll->q1 = 0;
	pll->q2 = 0;
	pll->low_amp_count = 0;
	pll->bad_freq_count = 0;
	pll->phase_error = 0.0f;
	pll->valid = 0;
	pll->seeded = 1;
	MyPLL_SetFilterCutoffs(pll, f);
	pll->f_cutoff = f;
	return 1;
}

/**
  * 函    数：5kHz 正交下变频 + EMF 高通/低通
  * 参    数：pll     该轮 PLL 状态
  * 参    数：emf_mv  4 点平均后的瞬时反电动势，mV
  * 返 回 值：无
  */
void MyPLL_Sample(MyPLL_t *pll, int16_t emf_mv)
{
	int32_t e;
	int32_t eac;
	int32_t idx, s, c;
	int32_t mi, mq;

	if (pll == 0)	{return;}

	e = (int32_t)emf_mv;
	pll->dc += (((e - pll->dc) * pll->hp_alpha) + 16384) >> 15;
	eac = e - pll->dc;

	/* EMF 低通：截止 = 1.5 × 粗估 6 次谐波频率，放在高通之后、混频之前 */
	pll->lp += (((eac - pll->lp) * pll->lp_alpha) + 16384) >> 15;
	eac = pll->lp;

	if (!pll->seeded)	{return;}

	pll->phase += pll->f_word;
	idx = (int32_t)(pll->phase >> 24) & 0xFF;
	s = MyPLL_SinQ15((uint8_t)idx);
	c = MyPLL_SinQ15((uint8_t)((idx + 64) & 0xFF));

	mi = (eac * c) >> 15;
	mq = -((eac * s) >> 15);

	pll->i1 += (((mi - pll->i1) * pll->pd_alpha) + 2048) >> 12;
	pll->i2 += (((pll->i1 - pll->i2) * pll->pd_alpha) + 2048) >> 12;
	pll->q1 += (((mq - pll->q1) * pll->pd_alpha) + 2048) >> 12;
	pll->q2 += (((pll->q1 - pll->q2) * pll->pd_alpha) + 2048) >> 12;
}

/* 每 2ms 的 PLL 环路更新 */
static void MyPLL_LoopUpdate(MyPLL_t *pll)
{
	float e;
	float f_cmd;
	float f_nco;
	int32_t amp2;
	int32_t lock_amp2;

	if (!pll->seeded)	{return;}

	e = (float)MyPLL_Atan2Q12(pll->q2, pll->i2) * (1.0f / 4096.0f);
	pll->phase_error = e;

	f_cmd = pll->f_int + pll->kp * e;
	if (f_cmd < EP_FREQ_MIN_HZ)		{f_cmd = EP_FREQ_MIN_HZ;}
	if (f_cmd > EP_FREQ_MAX_HZ)		{f_cmd = EP_FREQ_MAX_HZ;}
	pll->f_est = f_cmd;
	/* HPF/LPF 截止由宏定义 R 的反电动势粗估频率更新，不用 f_est */

	/* 频率一致性保护：如果 PLL 跑到粗估 6 次谐波频率的窗口外，
	   连续确认后直接用粗估重新播种，避免锁到 3 次/12 次等谐波。
	   这也让快速加减速时 PLL 跟丢后能立即拉回正确的 6 次谐波。 */
	if (pll->f_coarse > 0.0f && pll->coarse_rpm != 0.0f)
	{
		if (pll->f_est < EP_COARSE_GUARD_LO * pll->f_coarse ||
		    pll->f_est > EP_COARSE_GUARD_HI * pll->f_coarse)
		{
			if (pll->bad_freq_count < 255)	{pll->bad_freq_count ++;}
			if (pll->bad_freq_count >= EP_COARSE_GUARD_TICKS)
			{
				if (MyPLL_SeedRpm(pll, pll->coarse_rpm))
				{
					return;
				}
				pll->bad_freq_count = 0;
			}
		}
		else
		{
			pll->bad_freq_count = 0;
		}
	}
	else
	{
		pll->bad_freq_count = 0;
	}

	amp2 = pll->i2 * pll->i2 + pll->q2 * pll->q2;
	lock_amp2 = (int32_t)(EP_LOCK_AMP_MV * EP_LOCK_AMP_MV);
	if (amp2 > lock_amp2)
	{
		pll->low_amp_count = 0;
		pll->valid = 1;
		pll->f_out = f_cmd;
	}
	else
	{
		pll->valid = 0;
		if (pll->low_amp_count < EP_LOST_TIMEOUT_TICKS)
		{
			pll->low_amp_count ++;
		}
		if (pll->low_amp_count >= EP_LOST_TIMEOUT_TICKS)
		{
			MyPLL_Clear(pll);
			return;
		}
	}

	pll->f_int += pll->ki * e * EP_LOOP_TS_S;
	if (pll->f_int < EP_FREQ_MIN_HZ)	{pll->f_int = EP_FREQ_MIN_HZ;}
	if (pll->f_int > EP_FREQ_MAX_HZ)	{pll->f_int = EP_FREQ_MAX_HZ;}

	f_nco = pll->f_int + pll->kp * e;
	if (f_nco < EP_FREQ_MIN_HZ)		{f_nco = EP_FREQ_MIN_HZ;}
	if (f_nco > EP_FREQ_MAX_HZ)		{f_nco = EP_FREQ_MAX_HZ;}
	pll->f_word = (uint32_t)(f_nco * EP_PHASE_PER_HZ + 0.5f);
}

/**
  * 函    数：每 2ms 更新一次 PLL
  * 参    数：pll 该轮 PLL 状态
  * 返 回 值：无
  * 说    明：未播种时先用宏 R 粗估转速播种（需高于 EP_SEED_MIN_RPM），
  *           再跑相位/频率环。PllSpd 换算和方向判断由 SpeedEstimator 完成。
  */
void MyPLL_Update(MyPLL_t *pll)
{
	float cr;
	int32_t pr;

	if (pll == 0)	{return;}

	if (!pll->seeded)
	{
		cr = pll->coarse_rpm;
		pr = (int32_t)(cr < 0.0f ? -cr : cr);
		if (pr >= (int32_t)EP_SEED_MIN_RPM)
		{
			MyPLL_SeedRpm(pll, cr);
		}
	}

	MyPLL_LoopUpdate(pll);
}

/* 取 PLL 有效频率对应的输出轴 rpm 幅值 */
float MyPLL_GetOutputRpm(const MyPLL_t *pll)
{
	if (pll == 0 || !pll->seeded)	{return 0.0f;}
	return pll->f_out * 60.0f / (EP_EVENTS_PER_REV * EP_GEAR_RATIO);
}

/* 取当前宏 R 粗估转速（带方向） */
float MyPLL_GetCoarseRpm(const MyPLL_t *pll)
{
	if (pll == 0)	{return 0.0f;}
	return pll->coarse_rpm;
}

/* 取 PLL 锁定有效性：未播种或幅值不足时都不能把 PllSpd 当速度反馈 */
uint8_t MyPLL_IsValid(const MyPLL_t *pll)
{
	if (pll == 0)	{return 0;}
	return (pll->seeded && pll->valid) ? 1 : 0;
}
