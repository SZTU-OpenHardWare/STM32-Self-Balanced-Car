#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"

/*========== 02F 速度环：编码器反馈 + PI ==========
  本模块只保留编码器速度环。无感测速（HF+EMF、EMF+PLL、粗估/滤波和
  两段式切换）已经封装到 SpeedEstimator 模块，测电阻封装到
  ResistanceEstimator 模块，本文件不再直接引用 EmfSpd/HfEmfSpd/SpdFilt。

  一、环路结构
      速度环 10ms 一拍 -> 输出 CurRefL/CurRefR（mA） -> 20kHz 电流环跟踪 -> PWM
      两轮各一套 PI，积分器各自独立。

  二、测速
      编码器：按 50ms 窗口计数，分辨 2.94rpm/计数，作为速度环反馈。

  三、02F 的分工
      速度环反馈：编码器 EncSpd。
      HF+EMF：    只做 <200rpm 的无感测速。
      EMF+PLL：   只做 >200rpm 的无感测速。
      两轮的模式切换在 SpeedEstimator_Update10ms() 里完成。

  四、注意
      R 的在线修正解决的是铜温漂造成的 Ra 漂移；Ce 仍用 Motor.h 的冷态标定值。
      磁钢温漂造成的 Ce 误差、MOS 压降等仍会作为慢偏置进入反电动势测速，
      无感观测的精度仍受 Ce 标定影响。速度环已改用编码器，不受此限制。

  五、速度 PI（当前整定，10ms 节拍）
      Kp_Q12 = 5000，Ki_Q12 = 288。
      周期从 50ms 改成 10ms，但按用户要求 PID 系数保持当前值、不缩放：
      Ki 项每 10ms 执行一次，等效积分速率是 50ms 时的 5 倍。
      这是用户当前整定的有意选择；以后改周期不要再自动缩放这一项。
  ======================================================================*/
#define SL_Q			12						//速度环系数定点小数位数
#define SL_KP_Q12		5000					//Kp，Q12，单位mA/rpm
#define SL_KI_Q12		288					//Ki项每拍，Q12，单位mA/rpm；10ms节拍，保持当前值不缩放
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

volatile int16_t SpdActL, SpdActR;			//速度环实际转速（编码器），输出轴rpm
volatile int16_t EncSpdL, EncSpdR;			//编码器测速，输出轴rpm，速度环反馈
volatile int16_t SpdRefL, SpdRefR;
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
	EncSpdL = 0;
	EncSpdR = 0;
}

/**
  * 函    数：速度环使能/关闭
  * 参    数：En 1=速度环接管电流指令，0=放手
  * 返 回 值：无
  * 说    明：0->1 的瞬间清积分，避免上一段速度环的积分残留。
  */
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
  * 函    数：每50ms更新编码器显示测速
  * 参    数：EncL / EncR 编码器这50ms的增量（计数）
  * 返 回 值：无
  * 说    明：EncSpd 作为速度环反馈；50ms 更新一次，10ms PI 使用最近值。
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
  * 说    明：SpdAct 取编码器 EncSpd 作为速度环反馈，再按转速误差做 PI。
  */
void SpeedLoop_Update(void)
{
	SpdActL = EncSpdL;
	SpdActR = EncSpdR;

	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefR, SpdActR);
	}
}
