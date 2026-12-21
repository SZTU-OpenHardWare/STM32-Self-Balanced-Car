#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "Motor.h"                      //本工程用反电动势测速，取 EmfSpdL/EmfSpdR

/*================== 速度环：测速 + PI，输出即电流环目标 ==================
  一、环路结构
      速度环 50ms 一拍 -> 输出 CurRefL/CurRefR（mA） -> 20kHz 电流环跟踪 -> PWM
      两轮各一套 PI，积分器各自独立，一个轮子受阻不会拖另一个。

  二、被控对象
      电流环带宽 331Hz，远高于速度环 0.3Hz 量级，可当理想电流源看：
          i 指令 -> 实际电流，增益 1
      机械部分（实测 τm=0.2s、Ce_out=0.008395V/rpm、Ra=2.15Ω）：
          n(s)/i(s) = A/s，  A = Ra/(τm·Ce_out) = 1.280 rpm/(s·mA)
      即“多给 1mA 就多 1.28rpm/s 的加速度”，积分型对象，Kp 是主力。

  三、整定（ζ=0.707，ωn=2 rad/s）
      Kp = 2ζωn/A = 2×0.707×2/1.280 = 2.209 mA/rpm      -> Q12 = 9048
      Ki = ωn²/A  = 4/1.280        = 3.125 mA/(rpm·s)
      Ki·Ts = 3.125×0.05 = 0.15625 mA/rpm 每拍           -> Q12 = 640
      z 域校验（50ms 采样、半拍延迟）：ωc≈0.51Hz、PM≈53°。
      编码器一个计数=2.94rpm，乘 Kp 得 6.5mA 电流抖动，电流环跟得住。
      想更快就把 ωn 往上抬，按上面两式重算 Kp/Ki，别单独加大 Kp。

  四、输出限幅
      ±CL_REF_MAX(1200mA)，与电流环指令上限一致，MyPID 内部已按此限幅。
  ========================================================================*/
#define SL_Q			12						//速度环系数的定点小数位数
#define SL_KP_Q12		5000					//Kp，Q12，单位mA/rpm
#define SL_KI_Q12		600						//Ki*Ts，Q12，单位mA/rpm每拍
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

#define SL_FILT_SHIFT	3						//前馈用转速的平滑系数，1/8，即τ=8ms
#define SL_EMF_DB		3						//反电动势估算死区，rpm，绝对值小于它按0处理


volatile int16_t SpdActL, SpdActR;			//实测转速，输出轴rpm（1LSB=1rpm），50ms刷新
volatile int16_t SpdRefL, SpdRefR;
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的转速，Q4（1/16 rpm），给反电动势前馈
volatile uint8_t SpdLoopEn;					//1=速度环运行，输出写电流环目标；0=不干预

static MyPID_t PidSpdL, PidSpdR;			//两轮各一份速度PI状态

/**
  * 函    数：测速模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：清变量与积分器；上电后第一拍测速就会写入真实值
  */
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

/**
  * 函    数：速度环使能/关闭
  * 参    数：En 1=速度环接管电流指令，0=放手（电流指令由主循环按键给出）
  * 返 回 值：无
  * 说    明：0->1 的瞬间清积分，并把平滑转速锚到当前实测值，
  *           否则上次残留的积分或转速会直接推一个电流出去
  */
void SpeedLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!SpdLoopEn)
		{
			MyPID_Reset(&PidSpdL);
			MyPID_Reset(&PidSpdR);
			SpdFiltL = (int32_t)SpdActL << 4;
			SpdFiltR = (int32_t)SpdActR << 4;
			SpdLoopEn = 1;
		}
	}
	else
	{
		SpdLoopEn = 0;
	}
}

/**
  * 函    数：转速更新节拍，每50ms一次
  * 参    数：EncL / EncR 编码器增量，本工程不用，形参保留以兼容原有调用
  * 返 回 值：无
  * 说    明：转速取自反电动势估算值经8ms平滑后的结果（见 SpeedLoop_FilterTick），
  *           只更新转速，不碰电流指令
  */
void SpeedRPM_Update(int16_t EncL, int16_t EncR)
{
	(void)EncL;									//不用编码器，形参置空避免告警
	(void)EncR;

	SpdActL = (int16_t)(SpdFiltL >> 4);
	SpdActR = (int16_t)(SpdFiltR >> 4);

	if (SpdActL > -SL_EMF_DB && SpdActL < SL_EMF_DB)	{SpdActL = 0;}
	if (SpdActR > -SL_EMF_DB && SpdActR < SL_EMF_DB)	{SpdActR = 0;}
}

/**
  * 函    数：速度环节拍，每50ms一次
  * 参    数：EncL / EncR 编码器这段时间的增量（计数）
  * 返 回 值：无
  * 说    明：先由增量算出转速，再按转速误差做PI；
  *           使能时PI输出直接写电流环目标 CurRefL/CurRefR（mA），
  *           不使能时不写，让主循环的按键指令照常生效
  */
void SpeedLoop_Update(int16_t EncL, int16_t EncR)
{
	SpeedRPM_Update(EncL, EncR);

	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefR, SpdActR);
	}
}

/**
  * 函    数：转速平滑，每1ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：一阶低通（τ=8ms），直接在1ms的反电动势估算值上平滑，
  *           既压掉估算噪声，也供20kHz电流环算反电动势前馈
  */
void SpeedLoop_FilterTick(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}
