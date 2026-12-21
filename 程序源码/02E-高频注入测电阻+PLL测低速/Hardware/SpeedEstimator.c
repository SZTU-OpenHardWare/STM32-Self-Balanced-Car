#include "SpeedEstimator.h"
#include <math.h>

#define SE_PI				3.14159265f
#define SE_TWO_PI			6.28318531f

/*内部：清捕获和 PLL 状态，不重算系数*/
static void SpeedEstimator_ClearState(SpeedEstimator_t *est)
{
	uint8_t i;

	est->theta = 0.0f;
	est->f_int = 0.0f;
	est->f_est = 0.0f;
	est->f_out = 0.0f;
	est->phase_error = 0.0f;

	est->z1_re = 0.0f;
	est->z1_im = 0.0f;
	est->z2_re = 0.0f;
	est->z2_im = 0.0f;

	est->peak_abs = 0.0f;
	est->prev_ac = 0.0f;
	est->last_cross_frac = 0.0f;
	for (i = 0; i < 3; i ++)	{est->period_hist[i] = 0.0f;}

	est->tick = 0;
	est->last_cross_tick = 0;
	est->low_amp_count = 0;
	est->miss_count = 0;
	est->period_count = 0;
	est->have_last_cross = 0;
	est->armed = 0;
	est->valid = 0;

	#if SE_AUTO_SEED
		est->seeded = 0;
	#else
		est->seeded = 1;
		est->f_int = SE_INIT_FREQ_HZ;
		est->f_est = SE_INIT_FREQ_HZ;
		est->f_out = SE_INIT_FREQ_HZ;
	#endif
}

/**
  * 函    数：PLL 初始化
  * 参    数：est 实例
  * 返 回 值：无
  * 说    明：把环路系数算成常量，运行时只做乘加和三角函数。
  */
void SpeedEstimator_Init(SpeedEstimator_t *est)
{
	float omega_n;

	omega_n = SE_TWO_PI * SE_LOOP_FN_HZ;
	est->pd_alpha = 1.0f - expf(-SE_TWO_PI * SE_PD_LP_HZ * SE_TS_S);
	est->kp = SE_LOOP_ZETA * omega_n / SE_PI;			//Hz/rad
	est->ki = omega_n * omega_n / SE_TWO_PI;			//Hz/(rad·s)
	est->peak_alpha = 1.0f - expf(-SE_TS_S / SE_PEAK_TAU_S);

	SpeedEstimator_ClearState(est);
}

void SpeedEstimator_Reset(SpeedEstimator_t *est)
{
	SpeedEstimator_ClearState(est);
}

/**
  * 函    数：每 2ms 用新的 R_ac 更新 PLL
  * 参    数：est     实例
  * 参    数：r_ac_ohm 电阻交流分量，单位Ω
  * 返 回 值：无
  * 说    明：1) 更新幅度包络和过零粗捕获；
  *           2) 用正交下变频得到相位误差；
  *           3) 二型环路更新频率积分和 NCO；
  *           4) 幅值不足持续 500ms 时清状态，等待下一次捕获。
  */
void SpeedEstimator_Update(SpeedEstimator_t *est, float r_ac_ohm)
{
	float a;
	float s, c;
	float z_re, z_im;
	float e;
	float amp2;
	float lock_amp2;
	float f_cmd;
	float f_nco;

	est->tick ++;
	est->miss_count = 0;			//本拍有新的 R_ac，丢样计数清零

	/*滑动峰值包络，用于判断是否真的出现了换向纹波*/
	a = fabsf(r_ac_ohm);
	if (a > est->peak_abs)	{est->peak_abs = a;}
	else					{est->peak_abs += est->peak_alpha * (a - est->peak_abs);}

	/*---------------- 自动粗捕获：R_ac 正向过零周期 ----------------*/
	#if SE_AUTO_SEED
	if (!est->seeded)
	{
		float last;
		float period;
		float frac;
		float denom;
		float fseed;
		float avg;

		if (r_ac_ohm < -SE_SEED_HYST_OHM)
		{
			est->armed = 1;
		}

		if (est->armed && est->prev_ac < 0.0f && r_ac_ohm >= 0.0f)
		{
			denom = r_ac_ohm - est->prev_ac;
			frac = (denom != 0.0f) ? (-est->prev_ac / denom) : 0.0f;

			if (est->have_last_cross)
			{
				period = (float)(est->tick - 1u - est->last_cross_tick)
				       + (frac - est->last_cross_frac);

				if (period >= SE_SEED_PERIOD_MIN && period <= SE_SEED_PERIOD_MAX)
				{
					/*新周期和上一周期差太多就重新攒*/
					if (est->period_count > 0)
					{
						last = est->period_hist[est->period_count - 1];
						if (fabsf(period - last) > SE_SEED_PERIOD_TOL * last)
						{
							est->period_count = 0;
						}
					}

					if (est->period_count < 3)
					{
						est->period_hist[est->period_count] = period;
						est->period_count ++;
					}
					else
					{
						est->period_hist[0] = est->period_hist[1];
						est->period_hist[1] = est->period_hist[2];
						est->period_hist[2] = period;
					}

					if (est->period_count == 3 && est->peak_abs > SE_SEED_MIN_PEAK_OHM)
					{
						avg = (est->period_hist[0] + est->period_hist[1]
						     + est->period_hist[2]) / 3.0f;
						fseed = 1.0f / (avg * SE_TS_S);

						if (fseed >= SE_FREQ_MIN_HZ && fseed <= SE_FREQ_MAX_HZ)
						{
							/*把 NCO 放到粗测频率，进入闭环跟踪*/
							est->f_int = fseed;
							est->f_out = fseed;			//播种成功就给出粗测转速，避免先显示 0
							est->theta = 0.0f;
							est->z1_re = 0.0f;
							est->z1_im = 0.0f;
							est->z2_re = 0.0f;
							est->z2_im = 0.0f;
							est->period_count = 0;
							est->low_amp_count = 0;
							est->valid = 0;
							est->seeded = 1;
						}
						else
						{
							est->period_count = 0;
						}
					}
				}
				else
				{
					est->period_count = 0;
				}
			}

			est->have_last_cross = 1;
			est->last_cross_tick = est->tick - 1u;
			est->last_cross_frac = frac;
			est->armed = 0;
		}
	}
	#endif

	if (!est->seeded)
	{
		est->f_est = 0.0f;
		est->phase_error = 0.0f;
		est->valid = 0;
		est->prev_ac = r_ac_ohm;
		return;
	}

	/*---------------- 正交相干鉴相 ----------------*/
	s = sinf(est->theta);
	c = cosf(est->theta);
	z_re = r_ac_ohm * c;
	z_im = -r_ac_ohm * s;

	est->z1_re += est->pd_alpha * (z_re - est->z1_re);
	est->z1_im += est->pd_alpha * (z_im - est->z1_im);
	est->z2_re += est->pd_alpha * (est->z1_re - est->z2_re);
	est->z2_im += est->pd_alpha * (est->z1_im - est->z2_im);

	e = atan2f(est->z2_im, est->z2_re);
	est->phase_error = e;

	/*当前 NCO 频率（给观测/限幅用）*/
	f_cmd = est->f_int + est->kp * e;
	if (f_cmd < SE_FREQ_MIN_HZ)		{f_cmd = SE_FREQ_MIN_HZ;}
	if (f_cmd > SE_FREQ_MAX_HZ)		{f_cmd = SE_FREQ_MAX_HZ;}
	est->f_est = f_cmd;

	/*---------------- 幅值检测与失锁复位 ----------------*/
	amp2 = est->z2_re * est->z2_re + est->z2_im * est->z2_im;
	lock_amp2 = SE_LOCK_AMP_OHM * SE_LOCK_AMP_OHM;

	if (amp2 > lock_amp2)
	{
		est->low_amp_count = 0;
		est->valid = 1;
		est->f_out = f_cmd;			//只有幅值足够时才刷新显示用的保持频率
	}
	else
	{
		est->valid = 0;
		if (est->low_amp_count < SE_LOST_TIMEOUT_TICKS)
		{
			est->low_amp_count ++;
		}

		if (est->low_amp_count >= SE_LOST_TIMEOUT_TICKS)
		{
			SpeedEstimator_ClearState(est);
			return;
		}
	}

	/*---------------- 二型环路更新 ----------------*/
	est->f_int += est->ki * e * SE_TS_S;
	if (est->f_int < SE_FREQ_MIN_HZ)	{est->f_int = SE_FREQ_MIN_HZ;}
	if (est->f_int > SE_FREQ_MAX_HZ)	{est->f_int = SE_FREQ_MAX_HZ;}

	/*和 Python 模型一致：NCO 用更新后的积分器 + 比例项*/
	f_nco = est->f_int + est->kp * e;
	if (f_nco < SE_FREQ_MIN_HZ)		{f_nco = SE_FREQ_MIN_HZ;}
	if (f_nco > SE_FREQ_MAX_HZ)		{f_nco = SE_FREQ_MAX_HZ;}

	est->theta += SE_TWO_PI * f_nco * SE_TS_S;
	while (est->theta >= SE_TWO_PI)	{est->theta -= SE_TWO_PI;}
	while (est->theta < 0.0f)		{est->theta += SE_TWO_PI;}

	est->prev_ac = r_ac_ohm;
}

/**
  * 函    数：本轮没有新的 R_ac（原始 R 窗口无效）
  * 参    数：est 实例
  * 返 回 值：无
  * 说    明：PLL 已经锁定时不能把相位冻住，否则恢复输入后会有相位跳变；
  *           这里按当前积分频率把 NCO 外推一拍。tick 照常递增，粗捕获的
  *           过零周期因此仍按真实时间计算；连续丢失太久会由下面的超时直接
  *           清状态，跨过多个周期的坏周期也会被相邻周期容差筛掉。
  *           输出 f_out 保持不变，连续丢满 500ms 才清状态。
  */
void SpeedEstimator_Skip(SpeedEstimator_t *est)
{
	est->tick ++;
	if (est->miss_count < SE_LOST_TIMEOUT_TICKS)
	{
		est->miss_count ++;
	}

	if (est->seeded)
	{
		est->theta += SE_TWO_PI * est->f_int * SE_TS_S;		//按积分频率外推相位
		while (est->theta >= SE_TWO_PI)	{est->theta -= SE_TWO_PI;}
		while (est->theta < 0.0f)		{est->theta += SE_TWO_PI;}
		est->valid = 0;			//本拍无幅值信息，但输出仍保持 f_out
	}
	else
	{
		est->valid = 0;
	}

	if (est->miss_count >= SE_LOST_TIMEOUT_TICKS)
	{
		SpeedEstimator_ClearState(est);
	}
}

/**
  * 函    数：用外部粗略转速给 PLL 播种
  * 参    数：est      实例
  * 参    数：rpm_out  外部转速（输出轴 rpm），只取幅值
  * 返 回 值：1=播种成功，0=无效或超出频率范围
  * 说    明：只把 NCO 频率放到粗测值，之后的相位跟踪和频率修正仍由
  *           R_ac 的正交鉴相完成。用于过零粗捕获被三次谐波/噪声长时间
  *           卡住时，避免 PLL 长时间停在“未播种”状态。
  */
uint8_t SpeedEstimator_SeedRpm(SpeedEstimator_t *est, float rpm_out)
{
	float f;

	if (!(rpm_out > 0.0f))	{return 0;}
	f = rpm_out * SE_EVENTS_PER_REV * SE_GEAR_RATIO / 60.0f;
	if (f < SE_FREQ_MIN_HZ || f > SE_FREQ_MAX_HZ)	{return 0;}

	est->f_int = f;
	est->f_est = f;
	est->f_out = f;
	est->theta = 0.0f;
	est->phase_error = 0.0f;
	est->z1_re = 0.0f;
	est->z1_im = 0.0f;
	est->z2_re = 0.0f;
	est->z2_im = 0.0f;
	est->low_amp_count = 0;
	est->miss_count = 0;
	est->period_count = 0;
	est->have_last_cross = 0;
	est->armed = 0;
	est->valid = 0;
	est->seeded = 1;
	return 1;
}

uint8_t SpeedEstimator_IsSeeded(const SpeedEstimator_t *est)
{
	return est->seeded;
}

uint8_t SpeedEstimator_IsValid(const SpeedEstimator_t *est)
{
	return est->valid;
}

float SpeedEstimator_GetFrequencyHz(const SpeedEstimator_t *est)
{
	return est->f_est;
}

float SpeedEstimator_GetOutputRpm(const SpeedEstimator_t *est)
{
	if (!est->seeded)	{return 0.0f;}
	return est->f_out * 60.0f / (SE_EVENTS_PER_REV * SE_GEAR_RATIO);
}
