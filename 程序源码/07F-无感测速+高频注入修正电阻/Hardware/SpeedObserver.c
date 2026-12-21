#include <stdint.h>
#include "SpeedObserver.h"
#include "Motor.h"

#define SL_FILT_SHIFT	3			//1ms一阶低通，1/8，名义τ=8ms

volatile int16_t SpdActL, SpdActR;	//观测器输出，rpm
static volatile int16_t EmfSpdL, EmfSpdR;	//EMF瞬时估算，rpm
static volatile int32_t SpdFiltL, SpdFiltR;	//Q4，1/16rpm

/**
  * 函    数：用2ms同步平均电压/电流和在线R估算输出轴转速
  * 参    数：n       1=左轮，2=右轮
  * 参    数：UmV     2ms平均端电压，mV
  * 参    数：ImA     2ms平均电流，mA
  * 参    数：RaMohm  在线R，mΩ；<=0退回冷态宏
  * 返 回 值：输出轴rpm，同时写EmfSpd
  */
static int16_t SpeedObserver_CalcEMF(int8_t n, int16_t UmV, int16_t ImA, int RaMohm)
{
	int32_t DropMv, Rpm, CeUv;

	if (RaMohm <= 0)
	{
		RaMohm = (n == 1) ? EMF_RA_MOHM_L : EMF_RA_MOHM_R;
	}
	CeUv = (n == 1) ? EMF_CE_UV_PER_RPM_L : EMF_CE_UV_PER_RPM_R;

	DropMv = (int32_t)ImA * (int32_t)RaMohm / 1000;
	Rpm    = ((int32_t)UmV - DropMv) * 1000 / (int32_t)CeUv;

	if (Rpm >  32767)	{Rpm =  32767;}
	if (Rpm < -32768)	{Rpm = -32768;}

	if (n == 1)	{EmfSpdL = (int16_t)Rpm;}
	else		{EmfSpdR = (int16_t)Rpm;}

	return (int16_t)Rpm;
}

void SpeedObserver_Init(void)
{
	EmfSpdL = 0;
	EmfSpdR = 0;
	SpdFiltL = 0;
	SpdFiltR = 0;
	SpdActL = 0;
	SpdActR = 0;
}

void SpeedObserver_Anchor(void)
{
	SpdFiltL = (int32_t)EmfSpdL << 4;
	SpdFiltR = (int32_t)EmfSpdR << 4;
	SpdActL = EmfSpdL;
	SpdActR = EmfSpdR;
}

/**
  * 函    数：2ms任务：在线R + 2ms平均U/I 更新EMF
  * 参    数：左右2ms平均U/I和在线R
  * 返 回 值：无
  */
void SpeedObserver_UpdateEMF(int16_t UmVL, int16_t ImAL, int RaL_mOhm,
                             int16_t UmVR, int16_t ImAR, int RaR_mOhm)
{
	SpeedObserver_CalcEMF(1, UmVL, ImAL, RaL_mOhm);
	SpeedObserver_CalcEMF(2, UmVR, ImAR, RaR_mOhm);
}

/**
  * 函    数：1ms任务：EmfSpd → τ=8ms一阶低通 → SpdFilt(Q4)
  */
void SpeedObserver_FilterTick(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}

/**
  * 函    数：50ms任务：SpdFilt(Q4) → SpdAct(rpm)
  */
void SpeedObserver_Update(void)
{
	SpdActL = (int16_t)((SpdFiltL + 8) >> 4);
	SpdActR = (int16_t)((SpdFiltR + 8) >> 4);
}
