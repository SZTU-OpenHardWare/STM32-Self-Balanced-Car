#include "MyPLL.h"
#include "MyPLL_AlphaTable.h"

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

/* 一阶滤波截止频率（Q4 Hz）换算成 5kHz 采样下的 Q15 系数 */
static int32_t MyPLL_CalcAlphaQ15(int32_t cutoff_q4)
{
	int32_t idx;

	if (cutoff_q4 < 16)		{cutoff_q4 = 16;}		//1Hz
	if (cutoff_q4 > 36000)	{cutoff_q4 = 36000;}	//2250Hz

	/* 查 2Hz 步长的 Q15 表；四舍五入到最近的 2Hz。
	   cutoff_q4/32 即 cutoff_hz/2，加 16 做四舍五入。 */
	idx = (cutoff_q4 + 16) >> 5;
	if (idx < 0)		{idx = 0;}
	if (idx > 1125)		{idx = 1125;}
	return kMyPLLAlphaQ15[idx];
}

/* 按粗估的 6 次谐波频率（Q4 Hz）同时设置 EMF 高通和低通截止 */
static void MyPLL_SetFilterCutoffs(MyPLL_t *pll, int32_t coarse_freq_q4)
{
	int32_t hp_q4, lp_q4;

	hp_q4 = (coarse_freq_q4 * EP_EMF_HPF_NUM + EP_EMF_HPF_DEN / 2)
	        / EP_EMF_HPF_DEN;
	lp_q4 = (coarse_freq_q4 * EP_EMF_LPF_NUM + EP_EMF_LPF_DEN / 2)
	        / EP_EMF_LPF_DEN;
	pll->hp_alpha = MyPLL_CalcAlphaQ15(hp_q4);
	pll->lp_alpha = MyPLL_CalcAlphaQ15(lp_q4);
}

/* 输出轴 rpm -> 6 次换向谐波频率，只取幅值；返回 1=频率在合法范围内 */
static uint8_t MyPLL_RpmToFreq(int16_t rpm_out, int32_t *f_q4_out)
{
	int32_t a = (int32_t)rpm_out;
	int32_t f;

	if (a < 0)	{a = -a;}
	if (a == 0)	{return 0;}
	f = (a * EP_FREQ_Q4_PER_RPM_Q8) >> 8;
	if (f < EP_FREQ_Q4_MIN || f > EP_FREQ_Q4_MAX)	{return 0;}

	*f_q4_out = f;
	return 1;
}

/**
  * 函    数：PLL 系数初始化
  * 参    数：pll 该轮 PLL 状态
  * 返 回 值：无
  * 说    明：I/Q 低通系数固定为 Q12=704；PI 增益已在环路中写成
  *           整数乘移常数，不再需要运行时浮点计算。
  */
void MyPLL_Init(MyPLL_t *pll)
{
	if (pll == 0)	{return;}

	pll->pd_alpha = EP_PLL_PD_ALPHA_Q12;
	MyPLL_Clear(pll);
}

/**
  * 函    数：清 PLL 相位/频率/滤波器状态
  * 参    数：pll 该轮 PLL 状态
  * 返 回 值：无
  * 说    明：不动 pd_alpha，不动 20kHz 瞬时 EMF 采样历史。
  */
void MyPLL_Clear(MyPLL_t *pll)
{
	if (pll == 0)	{return;}

	pll->phase = 0;
	pll->f_word = 0;
	pll->f_int_q4 = 0;
	pll->f_est_q4 = 0;
	pll->f_out_q4 = 0;
	pll->phase_error_q12 = 0;

	pll->dc = 0;
	pll->lp = 0;
	pll->i1 = 0;
	pll->i2 = 0;
	pll->q1 = 0;
	pll->q2 = 0;
	pll->low_amp_count = 0;
	pll->bad_freq_count = 0;
	pll->f_coarse_q4 = 0;
	pll->coarse_rpm = 0;
	pll->seeded = 0;
	pll->valid = 0;
	MyPLL_SetFilterCutoffs(pll, EP_EMF_HPF_Q4);	//未播种时固定截止（低通 1.5 倍）
	pll->f_cutoff_q4 = 0;						//下一次合法粗估到来时立即重算截止
}

/**
  * 函    数：用 EMF 粗估转速更新 PLL 滤波器
  * 参    数：pll     该轮 PLL 状态
  * 参    数：rpm_out 粗估输出轴转速，rpm，带方向，int16
  * 返 回 值：无
  * 说    明：同时记录粗估转速（用于播种/判方向）和粗估 6 次谐波频率。
  */
void MyPLL_SetCoarseRpm(MyPLL_t *pll, int16_t rpm_out)
{
	int32_t f_q4;

	if (pll == 0)	{return;}

	pll->coarse_rpm = rpm_out;
	if (!MyPLL_RpmToFreq(rpm_out, &f_q4))	{return;}

	pll->f_coarse_q4 = f_q4;
	/* HPF/LPF 截止由粗估频率决定；粗估频率变化小于 4% 时沿用上次系数，
	   避免每 2ms 重算两次查表。截止跟随速度的更新率约 10~20ms 一次，
	   仍远快于 50ms 速度环。 */
	if (pll->f_cutoff_q4 > 0 &&
	    f_q4 * 100 > pll->f_cutoff_q4 * 96 &&
	    f_q4 * 100 < pll->f_cutoff_q4 * 104)
	{
		return;
	}

	pll->f_cutoff_q4 = f_q4;
	MyPLL_SetFilterCutoffs(pll, f_q4);
}

/**
  * 函    数：用 EMF 粗估转速给 PLL 播种
  * 参    数：pll     该轮 PLL 状态
  * 参    数：rpm_out 粗估输出轴转速，rpm，带方向，int16
  * 返 回 值：1=播种成功，0=频率超出范围
  */
uint8_t MyPLL_SeedRpm(MyPLL_t *pll, int16_t rpm_out)
{
	int32_t f_q4;

	if (pll == 0)	{return 0;}
	if (!MyPLL_RpmToFreq(rpm_out, &f_q4))	{return 0;}

	pll->f_int_q4 = f_q4;
	pll->f_est_q4 = f_q4;
	pll->f_out_q4 = f_q4;
	pll->f_coarse_q4 = f_q4;
	pll->coarse_rpm = rpm_out;
	pll->f_word = (uint32_t)f_q4 * (uint32_t)EP_PHASE_WORD_PER_Q4;
	pll->phase = 0;
	pll->i1 = 0;
	pll->i2 = 0;
	pll->q1 = 0;
	pll->q2 = 0;
	pll->low_amp_count = 0;
	pll->bad_freq_count = 0;
	pll->phase_error_q12 = 0;
	pll->valid = 0;
	pll->seeded = 1;
	MyPLL_SetFilterCutoffs(pll, f_q4);
	pll->f_cutoff_q4 = f_q4;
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
	int32_t e_q12;
	int32_t f_cmd_q4;
	int32_t f_nco_q4;
	int32_t amp2;

	if (!pll->seeded)	{return;}

	e_q12 = MyPLL_Atan2Q12(pll->q2, pll->i2);
	pll->phase_error_q12 = e_q12;

	f_cmd_q4 = pll->f_int_q4 + ((e_q12 * EP_PLL_KP_MUL) >> EP_PLL_KP_SHIFT);
	if (f_cmd_q4 < EP_FREQ_Q4_MIN)	{f_cmd_q4 = EP_FREQ_Q4_MIN;}
	if (f_cmd_q4 > EP_FREQ_Q4_MAX)	{f_cmd_q4 = EP_FREQ_Q4_MAX;}
	pll->f_est_q4 = f_cmd_q4;
	/* HPF/LPF 截止由反电动势粗估频率更新，不用 f_est */

	/* 频率一致性保护：如果 PLL 跑到粗估 6 次谐波频率的窗口外，
	   连续确认后直接用粗估重新播种，避免锁到 3 次/12 次等谐波。
	   这也让快速加减速时 PLL 跟丢后能立即拉回正确的 6 次谐波。 */
	if (pll->f_coarse_q4 > 0 && pll->coarse_rpm != 0)
	{
		if (f_cmd_q4 * 100 < pll->f_coarse_q4 * EP_COARSE_GUARD_LO_PCT ||
		    f_cmd_q4 * 100 > pll->f_coarse_q4 * EP_COARSE_GUARD_HI_PCT)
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
	if (amp2 > EP_LOCK_AMP2)
	{
		pll->low_amp_count = 0;
		pll->valid = 1;
		pll->f_out_q4 = f_cmd_q4;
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

	pll->f_int_q4 += (e_q12 * EP_PLL_KI_MUL) >> EP_PLL_KI_SHIFT;
	if (pll->f_int_q4 < EP_FREQ_Q4_MIN)	{pll->f_int_q4 = EP_FREQ_Q4_MIN;}
	if (pll->f_int_q4 > EP_FREQ_Q4_MAX)	{pll->f_int_q4 = EP_FREQ_Q4_MAX;}

	f_nco_q4 = pll->f_int_q4 + ((e_q12 * EP_PLL_KP_MUL) >> EP_PLL_KP_SHIFT);
	if (f_nco_q4 < EP_FREQ_Q4_MIN)	{f_nco_q4 = EP_FREQ_Q4_MIN;}
	if (f_nco_q4 > EP_FREQ_Q4_MAX)	{f_nco_q4 = EP_FREQ_Q4_MAX;}
	pll->f_word = (uint32_t)f_nco_q4 * (uint32_t)EP_PHASE_WORD_PER_Q4;
}

/**
  * 函    数：每 2ms 更新一次 PLL
  * 参    数：pll 该轮 PLL 状态
  * 返 回 值：无
  * 说    明：未播种时先用粗估转速播种（需高于 EP_SEED_MIN_RPM），
  *           再跑相位/频率环。PllSpd 换算和方向判断由 SpeedEstimator 完成。
  */
void MyPLL_Update(MyPLL_t *pll)
{
	if (pll == 0)	{return;}

	if (!pll->seeded)
	{
		int32_t pr = (int32_t)pll->coarse_rpm;
		if (pr < 0)	{pr = -pr;}
		if (pr >= EP_SEED_MIN_RPM)
		{
			MyPLL_SeedRpm(pll, pll->coarse_rpm);
		}
	}

	MyPLL_LoopUpdate(pll);
}

/* 取 PLL 有效频率对应的输出轴 rpm 幅值，int16 */
int16_t MyPLL_GetOutputRpm(const MyPLL_t *pll)
{
	int32_t rpm;

	if (pll == 0 || !pll->seeded)	{return 0;}
	rpm = (pll->f_out_q4 * EP_RPM_Q16_PER_FREQ_Q4 + 32768) >> 16;
	if (rpm < 0)		{rpm = 0;}
	if (rpm > 32767)	{rpm = 32767;}
	return (int16_t)rpm;
}

/* 取当前粗估转速（带方向） */
int16_t MyPLL_GetCoarseRpm(const MyPLL_t *pll)
{
	if (pll == 0)	{return 0;}
	return pll->coarse_rpm;
}

/* 取 PLL 锁定有效性：未播种或幅值不足时都不能把 PllSpd 当速度反馈 */
uint8_t MyPLL_IsValid(const MyPLL_t *pll)
{
	if (pll == 0)	{return 0;}
	return (pll->seeded && pll->valid) ? 1 : 0;
}
