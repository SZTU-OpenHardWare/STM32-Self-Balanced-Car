#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "SpeedObserver.h"              //SpdActL/R由观测器提供

/*========== 速度环：只保留PID参数和PI更新 ==========
  测速（EMF、在线R、8ms低通、SpdAct）全部在 SpeedObserver.c/.h。
  本文件只负责：
    - 速度给定 SpdRefL/R
    - 速度环 PI 状态和输出 CurRefL/R
    - 50ms 更新
  ==================================================*/
#define SL_Q			12
#define SL_KP_Q12		5000					//Kp，Q12
#define SL_KI_Q12		600						//Ki·Ts，Q12（50ms）
#define SL_OUT_MAX		CL_REF_MAX

volatile int16_t SpdRefL, SpdRefR;
volatile uint8_t SpdLoopEn;

static MyPID_t PidSpdL, PidSpdR;

void SpeedLoop_Init(void)
{
	MyPID_Init(&PidSpdL, SL_KP_Q12, SL_KI_Q12, 0, SL_OUT_MAX, SL_Q);
	MyPID_Init(&PidSpdR, SL_KP_Q12, SL_KI_Q12, 0, SL_OUT_MAX, SL_Q);

	SpdLoopEn = 0;
	SpdRefL = 0;
	SpdRefR = 0;
}

void SpeedLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!SpdLoopEn)
		{
			MyPID_Reset(&PidSpdL);
			MyPID_Reset(&PidSpdR);
			SpdLoopEn = 1;
		}
	}
	else
	{
		SpdLoopEn = 0;
	}
}

/**
  * 函    数：速度环节拍，50ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：SpdAct 由 SpeedObserver_Update() 先更新；这里只做PI。
  */
void SpeedLoop_Update(void)
{
	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefR, SpdActR);
	}
}
