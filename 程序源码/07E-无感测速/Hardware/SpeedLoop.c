#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "Motor.h"                      //反电动势测速：EmfSpdL/EmfSpdR

/*================== 7E 无感测速：速度环 ==================
  一、和 7D 的根本差别
      7D 用“编码器 + 反电动势”互补融合，编码器做绝对基准；
      7E 把编码器全部拿掉，速度反馈只剩反电动势：
          1ms  GetSpeed_FromEMF() -> EmfSpdL/R
          1ms  SpeedLoop_FilterTick()，τ=8ms -> SpdFiltL/R（Q4）
          50ms SpeedLoop_Update()，SpdAct = SpdFilt/16 -> 速度PI
      因此本工程不调用 Encoder_Init / Encoder_Get，模拟采购不到编码电机。

  二、反电动势测速的固有代价
      · 零速/极低速：反电动势与转速成正比，0rpm 时输出为 0，
        估算噪声和死区都很大，速度环起步只能靠积分把车“推”起来；
      · 偏置：Ra、Ce 的标定误差、MOS 压降、温漂都会变成转速慢偏置，
        没有编码器做基准，这个偏置无法被自动修掉；
      · 位置环：PosErr 由 SpdAct 累加，偏置会让位置误差缓慢漂移；
      · 电流瞬态：δRa·I/Ce 会直接叠在转速上，电流越大误差越大。
      这些不是代码 bug，是无感测速的物理边界。

  三、速度环整定
      沿用 7D 的 PI 参数（Kp=5000/4096≈1.22mA/rpm，Ki·Ts=600/4096≈0.146）。
      反电动势反馈比编码器快，但零速段没有反馈，实际起步可能偏软；
      若上板发现低速爬行或起动困难，优先把 Kp 稍降、Ki 稍加，不要动
      电流环参数。

  四、输出
      速度环输出仍写 CurRefL/CurRefR（mA），由 20kHz 电流环跟踪。
  =========================================================*/
#define SL_Q			12
#define SL_KP_Q12		5000
#define SL_KI_Q12		600
#define SL_OUT_MAX		CL_REF_MAX
#define SL_FILT_SHIFT	5			//反电动势 1ms 估算的 8ms 一阶低通

volatile int16_t SpdActL, SpdActR;			//实测转速，rpm，来自反电动势
volatile int16_t SpdRefL, SpdRefR;
volatile int32_t SpdFiltL, SpdFiltR;		//Q4，反电动势 8ms 低通
volatile uint8_t SpdLoopEn;

static MyPID_t PidSpdL, PidSpdR;

void SpeedLoop_Init(void)
{
	MyPID_Init(&PidSpdL, SL_KP_Q12, SL_KI_Q12, 0, SL_OUT_MAX, SL_Q);
	MyPID_Init(&PidSpdR, SL_KP_Q12, SL_KI_Q12, 0, SL_OUT_MAX, SL_Q);

	SpdLoopEn = 0;
	SpdRefL = 0;
	SpdRefR = 0;
	SpdActL = 0;
	SpdActR = 0;
	SpdFiltL = 0;
	SpdFiltR = 0;
}

void SpeedLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!SpdLoopEn)
		{
			MyPID_Reset(&PidSpdL);
			MyPID_Reset(&PidSpdR);
			/*把低通状态锚到当前反电动势估算值，避免使能瞬间从 0 爬到实际转速*/
			SpdFiltL = (int32_t)EmfSpdL << 4;
			SpdFiltR = (int32_t)EmfSpdR << 4;
			SpdActL = EmfSpdL;
			SpdActR = EmfSpdR;
			SpdLoopEn = 1;
		}
	}
	else
	{
		SpdLoopEn = 0;
	}
}

/**
  * 函    数：速度环节拍，50ms 一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：SpdFilt 是 Q4（1/16 rpm），加 8 做四舍五入后右移 4 位得到 rpm。
  *           即使速度环未使能，也更新 SpdAct，供显示/位置环/轮速修正使用。
  */
void SpeedLoop_Update(void)
{
	SpdActL = (int16_t)((SpdFiltL + 8) >> 4);
	SpdActR = (int16_t)((SpdFiltR + 8) >> 4);

	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefR, SpdActR);
	}
}

/**
  * 函    数：反电动势转速平滑，1ms 一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：τ=8ms 一阶低通，压掉 1ms 估算噪声；
  *           状态 Q4，避免低转速时整数右移截断成 0。
  */
void SpeedLoop_FilterTick(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}
