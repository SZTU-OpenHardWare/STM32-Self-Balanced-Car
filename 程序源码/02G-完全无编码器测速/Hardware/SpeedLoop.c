#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "SpeedEstimator.h"

/*========== 02G 速度环：两段式无感测速反馈 + PI ==========
  02G 完全去掉编码器：速度环反馈直接取 SpeedEstimator 的两段式输出 SenSpd
  （<200rpm 用 HF+EMF，>200rpm 用 EMF+PLL）。无感测速算法仍全部在
  SpeedEstimator/ResistanceEstimator 模块中，本文件只做速度给定平滑和速度 PI。

  一、环路结构
      速度环 10ms 一拍 -> 输出 CurRefL/CurRefR（mA） -> 20kHz 电流环跟踪 -> PWM
      两轮各一套 PI，积分器各自独立。

  二、测速
      速度反馈：SpeedEstimator 输出的 SenSpd（两段式无感测速）。

  三、02G 的分工
      速度环反馈：SenSpd。
      HF+EMF：    只做 <200rpm 的无感测速。
      EMF+PLL：   只做 >200rpm 的无感测速。
      两轮的模式切换在 SpeedEstimator_Update10ms() 里完成。

  四、注意
      R 的在线修正解决的是铜温漂造成的 Ra 漂移；Ce 仍用 Motor.h 的冷态标定值。
      磁钢温漂造成的 Ce 误差、MOS 压降等仍会作为慢偏置进入反电动势测速，
      速度环现在直接使用无感测速，因此也会受到 R/Ce 标定和模式切换的影响。

  五、速度 PI（当前整定，10ms 节拍）
      Kp_Q12 = 5000，Ki_Q12 = 288。
      周期从 50ms 改成 10ms，但按用户要求 PID 系数保持当前值、不缩放：
      Ki 项每 10ms 执行一次，等效积分速率是 50ms 时的 5 倍。
      这是用户当前整定的有意选择；以后改周期不要再自动缩放这一项。

  六、速度给定平滑
      遥控器和按键只写 SpdCmdL/R；本模块每 10ms 让 SpdRefL/R 向目标
      最多变化 SL_REF_STEP_RPM（100rpm/s × 10ms = 1rpm），
      再把这个平滑后的 SpdRef 送入速度 PI。
  ======================================================================*/
#define SL_Q			12						//速度环系数定点小数位数
#define SL_KP_Q12		5000					//Kp，Q12，单位mA/rpm
#define SL_KI_Q12		288					//Ki项每拍，Q12，单位mA/rpm；10ms节拍，保持当前值不缩放
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

volatile int16_t SpdActL, SpdActR;			//速度环实际转速（SenSpd），输出轴rpm
volatile int16_t SpdCmdL, SpdCmdR;			//遥控器/按键速度指令目标，输出轴rpm
volatile int16_t SpdRefL, SpdRefR;
volatile uint8_t SpdLoopEn;					//1=速度环运行，输出写电流环目标；0=不干预

static MyPID_t PidSpdL, PidSpdR;			//两轮各一份速度PI状态

/* 速度给定限速：向目标最多走 SL_REF_STEP_RPM，避免指令阶跃进入 PI */
static int16_t SpeedLoop_RampRef(int16_t Ref, int16_t Cmd)
{
	int32_t Diff = (int32_t)Cmd - (int32_t)Ref;

	if (Diff > SL_REF_STEP_RPM)
	{
		Ref = (int16_t)(Ref + SL_REF_STEP_RPM);
	}
	else if (Diff < -SL_REF_STEP_RPM)
	{
		Ref = (int16_t)(Ref - SL_REF_STEP_RPM);
	}
	else
	{
		Ref = Cmd;
	}
	return Ref;
}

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
	SpdCmdL = 0;
	SpdCmdR = 0;
	SpdRefL = 0;
	SpdRefR = 0;
	SpdActL = 0;
	SpdActR = 0;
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
  * 函    数：速度环节拍，每10ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：SpdAct 取两段式无感输出 SenSpd 作为速度环反馈；每 10ms
  *           先把 SpdRef 向 SpdCmd 限速靠近，再按转速误差做 PI。
  */
void SpeedLoop_Update(void)
{
	SpdActL = SenSpdL;
	SpdActR = SenSpdR;

	/* 遥控器和按键的阶跃指令在这里变成斜坡：最多 1rpm/10ms = 100rpm/s */
	SpdRefL = SpeedLoop_RampRef(SpdRefL, SpdCmdL);
	SpdRefR = SpeedLoop_RampRef(SpdRefR, SpdCmdR);

	if (SpdLoopEn)
	{
		CurRefL = (int16_t)MyPID_Compute(&PidSpdL, SpdRefL, SpdActL);
		CurRefR = (int16_t)MyPID_Compute(&PidSpdR, SpdRefR, SpdActR);
	}
}
