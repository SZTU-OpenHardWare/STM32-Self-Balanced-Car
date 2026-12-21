#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "SpeedEstimator.h"              //SenSpd由02G测速架构提供

/*========== 速度环：只保留PID参数和PI更新 ==========
  测速（20kHz EMF、PLL、两段式 SenSpd）全部在 02G 风格的
  SpeedEstimator/MyPLL/MyEMFCalculator 模块中。
  本文件只负责：
    - 速度给定 SpdRefL/R（原始目标）与非对称限速后的 SpdRefCmdL/R
    - SpdActL/R = SenSpdL/R（本工程控制环仍为50ms）
    - 速度环 PI 状态和输出 CurRefL/R
    - 50ms 更新（加速100rpm/s，减速不限）
  ==================================================*/
#define SL_Q			12
#define SL_KP_Q12		5000					//Kp，Q12
#define SL_KI_Q12		600						//Ki·Ts，Q12（50ms）
#define SL_OUT_MAX		CL_REF_MAX

volatile int16_t SpdActL, SpdActR;
volatile int16_t SpdRefL, SpdRefR;
volatile int16_t SpdRefCmdL, SpdRefCmdR;
volatile uint8_t SpdLoopEn;

static MyPID_t PidSpdL, PidSpdR;

void SpeedLoop_Init(void)
{
	MyPID_Init(&PidSpdL, SL_KP_Q12, SL_KI_Q12, 0, SL_OUT_MAX, SL_Q);
	MyPID_Init(&PidSpdR, SL_KP_Q12, SL_KI_Q12, 0, SL_OUT_MAX, SL_Q);

	SpdLoopEn = 0;
	SpdActL = 0;
	SpdActR = 0;
	SpdRefL = 0;
	SpdRefR = 0;
	SpdRefCmdL = 0;
	SpdRefCmdR = 0;
}

void SpeedLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!SpdLoopEn)
		{
			MyPID_Reset(&PidSpdL);
			MyPID_Reset(&PidSpdR);
			SpeedLoop_ResetRamp();
			SpdLoopEn = 1;
		}
	}
	else
	{
		SpdLoopEn = 0;
		SpeedLoop_ResetRamp();
	}
}

void SpeedLoop_ResetRamp(void)
{
	SpdRefCmdL = 0;
	SpdRefCmdR = 0;
}

/**
  * 函    数：单轮速度指令的非对称变化率限制
  * 参    数：target 原始目标 rpm；prev 上一拍实际指令 rpm
  * 返 回 值：本拍实际指令 rpm
  * 说    明：加速（速度幅值增大）每拍最多走 SL_ACCEL_STEP_RPM；
  *           减速（幅值减小或回零）不限速，可直接跳到目标。
  *           目标与当前方向相反时，本拍先回到 0（减速不限），下一拍
  *           再从 0 按加速限速走向目标，避免方向反转时瞬间反向加速。
  */
static int16_t SpeedLoop_RampRef(int16_t target, int16_t prev)
{
	int32_t t = (int32_t)target;
	int32_t p = (int32_t)prev;
	int32_t tAbs, pAbs, step;

	if (t > MAX_SPEED_RPM)		{t = MAX_SPEED_RPM;}
	if (t < -MAX_SPEED_RPM)		{t = -MAX_SPEED_RPM;}

	if (t == 0)					{return 0;}
	if (p == 0)
	{
		tAbs = (t > 0) ? t : -t;
		if (tAbs <= SL_ACCEL_STEP_RPM)	{return (int16_t)t;}
		return (int16_t)((t > 0) ? SL_ACCEL_STEP_RPM : -SL_ACCEL_STEP_RPM);
	}

	/* 方向反转：先回零，本拍不向反方向加速 */
	if ((t > 0) != (p > 0))		{return 0;}

	tAbs = (t > 0) ? t : -t;
	pAbs = (p > 0) ? p : -p;

	/* 减速或已到目标：不限速 */
	if (tAbs <= pAbs)			{return (int16_t)t;}

	/* 加速：每拍最多走 SL_ACCEL_STEP_RPM */
	step = tAbs - pAbs;
	if (step > SL_ACCEL_STEP_RPM)	{step = SL_ACCEL_STEP_RPM;}
	return (int16_t)((t > 0) ? (p + step) : (p - step));
}

/* 每50ms更新实际速度指令：加速限100rpm/s，减速不限 */
void SpeedLoop_UpdateRamp(void)
{
	SpdRefCmdL = SpeedLoop_RampRef(SpdRefL, SpdRefCmdL);
	SpdRefCmdR = SpeedLoop_RampRef(SpdRefR, SpdRefCmdR);
}

/**
  * 函    数：速度环节拍，50ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：先把两段式无感输出 SenSpd 转成本环反馈 SpdAct，再用
  *           非对称限速后的 SpdRefCmd 做PI。
  */
void SpeedLoop_Update(void)
{
	SpdActL = SenSpdL;
	SpdActR = SenSpdR;

	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefCmdL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefCmdR, SpdActR);
	}
}
