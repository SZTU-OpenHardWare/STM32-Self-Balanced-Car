#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "Motor.h"                      //取 EmfSpdL/EmfSpdR

/*========== 02E 速度环：沿用 02D 的高频注入修正R后反电动势测速 + PI ==========
  02E 新增的电阻纹波 PLL（SpeedEstimator）只做低速观测，
  其输出 PllSpdL/R 不进入本文件、不参与速度 PI。
  一、环路结构
      速度环 10ms 一拍 -> 输出 CurRefL/CurRefR（mA） -> 20kHz 电流环跟踪 -> PWM
      两轮各一套 PI，积分器各自独立。

  二、测速
      反电动势：n = (U − I·R)/Ce。
                U、I 取 500Hz 注入下 2ms(40点)同步平均值，注入交流分量被扣掉；
                R 由同一套 2ms 数据在线估计（电流逆滤波 + RL最小二乘）；
                R 无效时退回 Motor.h 冷态宏。
      编码器：  仍按 50ms 窗口计数，分辨 2.94rpm/计数。
                 本工程只把它作为显示基准，不进入速度环反馈。

  三、为什么不用编码器融合
      本工程要验证“高频注入实时修正电枢电阻后，反电动势本身能不能做速度反馈”。
      所以 SpdAct 直接取 8ms 低通后的 EmfSpd；编码器只显示和算相对误差。
      编码器不参与 SpdAct，避免把融合器的修正量误算进“EMF+HF”的误差。

  四、注意
      R 的在线修正解决的是铜温漂造成的 Ra 漂移；Ce 仍用 Motor.h 的冷态标定值。
      磁钢温漂造成的 Ce 误差、MOS 压降等仍会作为慢偏置进入反电动势测速，
      速度环积分可以把它们压掉，但低速/大电流时精度仍受 Ce 标定影响。

  五、速度 PI（当前整定，10ms 节拍）
      Kp_Q12 = 12000，Ki_Q12 = 12880。
      周期从 50ms 改成 10ms，但按用户要求 PID 系数保持当前值、不缩放：
      Ki 项每 10ms 执行一次，等效积分速率是 50ms 时的 5 倍。
      这是用户当前整定的有意选择；以后改周期不要再自动缩放这一项。
  ======================================================================*/
#define SL_Q			12						//速度环系数定点小数位数
#define SL_KP_Q12		9000					//Kp，Q12，单位mA/rpm
#define SL_KI_Q12		888					//Ki项每拍，Q12，单位mA/rpm；10ms节拍，保持当前值不缩放
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

#define SL_FILT_SHIFT	5						//EMF 平滑系数，1/8，τ=8ms

volatile int16_t SpdActL, SpdActR;			//速度环实际转速（EMF+HF），输出轴rpm
volatile int16_t EncSpdL, EncSpdR;			//编码器测速，输出轴rpm，仅显示/对比
volatile int16_t SpdRefL, SpdRefR;
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的反电动势转速，Q4（1/16 rpm）
volatile uint8_t SpdLoopEn;					//1=速度环运行，输出写电流环目标；0=不干预

static MyPID_t PidSpdL, PidSpdR;			//两轮各一份速度PI状态

/**
  * 函    数：速度环初始化
  * 参    数：无
  * 返 回 值：无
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
	EncSpdL = 0;
	EncSpdR = 0;
}

/**
  * 函    数：速度环使能/关闭
  * 参    数：En 1=速度环接管电流指令，0=放手
  * 返 回 值：无
  * 说    明：0->1 的瞬间清积分，并把 EMF 平滑值锚到当前 SpdAct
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
  * 函    数：每50ms更新编码器显示测速
  * 参    数：EncL / EncR 编码器这50ms的增量（计数）
  * 返 回 值：无
  * 说    明：EncSpd 只用于显示/相对误差对比，不进入 SpdAct 和速度 PI。
  */
void SpeedLoop_EncoderUpdate(int16_t EncL, int16_t EncR)
{
	int32_t EncQ4L = ((int32_t)EncL * SL_ENC_TO_RPM_Q12) >> (SL_Q - 4);	//Q4
	int32_t EncQ4R = ((int32_t)EncR * SL_ENC_TO_RPM_Q12) >> (SL_Q - 4);

	EncSpdL = (int16_t)((EncQ4L + 8) >> 4);		//+8：Q4转rpm四舍五入
	EncSpdR = (int16_t)((EncQ4R + 8) >> 4);
}

/**
  * 函    数：速度环节拍，每10ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：SpdAct 只取 SpdFilt（8ms低通后的EMF，Q4）转 rpm；
  *           再按转速误差做 PI，使能时输出写 CurRefL/CurRefR。
  *           编码器测速由 50ms 的 SpeedLoop_EncoderUpdate 单独更新，不参与这里。
  */
void SpeedLoop_Update(void)
{
	int32_t ActL = (SpdFiltL + 8) >> 4;
	int32_t ActR = (SpdFiltR + 8) >> 4;

	SpdActL = (int16_t)ActL;
	SpdActR = (int16_t)ActR;

	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefR, SpdActR);
	}
}

/**
  * 函    数：反电动势转速平滑，每1ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：一阶低通（τ=8ms）压掉 500Hz 注入残余、20kHz 纹波和电流环 PI 抖动
  */
void SpeedLoop_FilterTick(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}
