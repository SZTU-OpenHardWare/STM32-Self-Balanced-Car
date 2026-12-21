#include "ResistanceEstimator.h"
#include <math.h>

#define RE_PI				3.14159265f

/**
  * 函    数：电阻滤波器初始化
  * 参    数：est            实例
  * 参    数：initial_dc_ohm 初始平均电阻，单位Ω
  * 返 回 值：无
  * 说    明：预先算好一阶高通/低通系数，运行时只做乘加。
  */
void ResistanceEstimator_Init(ResistanceEstimator_t *est, float initial_dc_ohm)
{
	est->hp_alpha = 1.0f - expf(-2.0f * RE_PI * RE_HPF_HZ * RE_SAMPLE_TS_S);
	est->lp_alpha = 1.0f - expf(-2.0f * RE_PI * RE_LPF_HZ * RE_SAMPLE_TS_S);
	ResistanceEstimator_Reset(est, initial_dc_ohm);
}

/**
  * 函    数：清电阻滤波状态
  * 参    数：est            实例
  * 参    数：initial_dc_ohm 重新装入的平均电阻
  * 返 回 值：无
  */
void ResistanceEstimator_Reset(ResistanceEstimator_t *est, float initial_dc_ohm)
{
	est->raw_ohm = initial_dc_ohm;
	est->r_dc_ohm = initial_dc_ohm;
	est->r_ac_ohm = 0.0f;
	est->valid = 0;
}

/**
  * 函    数：每 2ms 更新一次 R 的高通/低通
  * 参    数：est       实例
  * 参    数：raw_mohm  高频注入测得的原始 R，单位 mΩ
  * 返 回 值：1=有效并已更新，0=无效
  * 说    明：R_dc 是一阶低通，R_ac 是 raw-R_dc 后再低通。
  *           先更新 R_dc，再用同一拍 raw 计算高通输出，避免多一拍延迟。
  */
uint8_t ResistanceEstimator_Update(ResistanceEstimator_t *est, int16_t raw_mohm)
{
	float raw;
	float hp;

	if (raw_mohm <= 0)
	{
		est->valid = 0;
		return 0;
	}

	raw = (float)raw_mohm * 0.001f;
	est->raw_ohm = raw;

	/* R_dc：慢速平均，用它做高通基线 */
	est->r_dc_ohm += est->hp_alpha * (raw - est->r_dc_ohm);

	/* R_ac：raw - R_dc，再经低通压高频噪声 */
	hp = raw - est->r_dc_ohm;
	est->r_ac_ohm += est->lp_alpha * (hp - est->r_ac_ohm);

	est->valid = 1;
	return 1;
}

float ResistanceEstimator_GetDc(const ResistanceEstimator_t *est)
{
	return est->r_dc_ohm;
}

float ResistanceEstimator_GetAc(const ResistanceEstimator_t *est)
{
	return est->r_ac_ohm;
}
