#include "MyEMFCalculator.h"
#include "Motor.h"

/**
  * 函    数：反电动势估算实例初始化
  * 参    数：calc  该轮 EMF 估算状态
  * 参    数：wheel 1=左轮，2=右轮
  * 返 回 值：无
  * 说    明：绑定该轮的 R/L/Ce 宏，并清 20kHz 采样历史。
  */
void MyEMFCalculator_Init(MyEMFCalculator_t *calc, uint8_t wheel)
{
	if (calc == 0)	{return;}

	calc->wheel = (wheel == 1) ? 1 : 2;
	MyEMFCalculator_ResetSample(calc);
}

/**
  * 函    数：清 20kHz 瞬时 EMF 采样历史
  * 参    数：calc 该轮 EMF 估算状态
  * 返 回 值：无
  * 说    明：电流环复位时调用；不清 PLL 锁定状态和轮号。
  */
void MyEMFCalculator_ResetSample(MyEMFCalculator_t *calc)
{
	if (calc == 0)	{return;}

	calc->emf_prev_act = 0;
	calc->emf_prev_inv = 0;
	calc->emf_sum = 0;
	calc->emf_div = 0;
}

/**
  * 函    数：20kHz 瞬时 EMF 采样（单轮）
  * 参    数：calc     该轮 EMF 估算状态
  * 参    数：Act      本拍 ADC 电流，mA
  * 参    数：PrevDuty 上一拍实际总 CCR
  * 参    数：EmfMv    4 点平均凑满时输出新的 5kHz EMF，mV
  * 返 回 值：1=本拍输出新的 5kHz 平均 EMF，0=尚未凑满
  * 说    明：先做 100µs RC 逆滤波，再按 E = U - I·R_macro - L·di/dt 计算，
  *           每 4 点取平均。算法与原 CurrentLoop/SpeedEstimator 完全一致。
  */
uint8_t MyEMFCalculator_Sample(MyEMFCalculator_t *calc,
                               int16_t Act, int16_t PrevDuty,
                               int16_t *EmfMv)
{
	int32_t RaMahm, Luh;
	int32_t num, inv, iAvgq4, diq4, dropL, lendL = 0, eL;

	if (calc == 0 || EmfMv == 0)	{return 0;}

	if (calc->wheel == 1)
	{
		RaMahm = EMF_RA_MOHM_L;
		Luh = EMF_L_UH_L;
	}
	else
	{
		RaMahm = EMF_RA_MOHM_R;
		Luh = EMF_L_UH_R;
	}

	num = (int32_t)Act * 256 - EMF_RC_A_Q8 * calc->emf_prev_act;
	inv = (num * EMF_RC_INV_Q8 + 128) >> 8;
	iAvgq4 = (inv + calc->emf_prev_inv) >> 5;
	diq4 = (inv - calc->emf_prev_inv) >> 4;
	dropL = (RaMahm * iAvgq4) / 16000;

	#if EMF_PLL_L_COMP
	lendL = (Luh * diq4) / 800;
	#endif
	eL = ((int32_t)PrevDuty * 7) / 2 - dropL - lendL;

	calc->emf_prev_act = Act;
	calc->emf_prev_inv = inv;

	calc->emf_sum += eL;
	calc->emf_div ++;
	if (calc->emf_div >= 4)
	{
		calc->emf_div = 0;
		*EmfMv = (int16_t)(calc->emf_sum / 4);
		calc->emf_sum = 0;
		return 1;
	}
	return 0;
}

/**
  * 函    数：2ms 平均 EMF 换算输出轴转速
  * 参    数：calc   该轮 EMF 估算状态（提供轮号和 Ce）
  * 参    数：UmV    平均端电压，mV
  * 参    数：ImA    平均电流，mA
  * 参    数：RaMohm 本轮电阻，mΩ；<=0 时回退宏定义 R
  * 返 回 值：输出轴转速，rpm，带方向
  * 说    明：EMF = UmV - ImA × R，再按 Ce 换算；结果限幅到 int16_t。
  */
int16_t MyEMFCalculator_CalcRpm(const MyEMFCalculator_t *calc,
                                int16_t UmV, int16_t ImA, int16_t RaMohm)
{
	int32_t DropMv, Rpm, CeUv;

	if (calc == 0)	{return 0;}

	if (RaMohm <= 0)
	{
		RaMohm = (calc->wheel == 1) ? EMF_RA_MOHM_L : EMF_RA_MOHM_R;
	}
	CeUv = (calc->wheel == 1) ? EMF_CE_UV_PER_RPM_L : EMF_CE_UV_PER_RPM_R;

	DropMv = (int32_t)ImA * (int32_t)RaMohm / 1000;
	Rpm    = ((int32_t)UmV - DropMv) * 1000 / (int32_t)CeUv;

	if (Rpm >  32767)	{Rpm =  32767;}
	if (Rpm < -32768)	{Rpm = -32768;}
	return (int16_t)Rpm;
}
