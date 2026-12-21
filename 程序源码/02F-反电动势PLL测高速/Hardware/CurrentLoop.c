#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "ADC.h"
#include "Motor.h"
#include "MyPID.h"
#include "CurrentLoop.h"
#include "ResistanceEstimator.h"
#include "SpeedEstimator.h"
#include "MyHFI.h"

/*================== 设计依据（实测参数整定，ζ_eq=0.85） ==================
  被控对象  G(s) = 1/[R(1 + τe·s)]，R = 2.15 Ω

  电枢时间常数
      τe = L / R = 1.264mH / 2.15Ω = 588us
      实测路径：堵转阶跃，读数已含 111us 采样滤波，t63 = 710us
      两级串联反解：τe = t63 − 1.1×τf = 710 − 122 = 588us
      注意：直接把 t63 当 τe 会高估 21%，得到 1.53mH

  采样滤波
      τf = 111us，一阶低通，接在反馈通道上
      对环路增益来说它就是额外的被控对象极点，位置在前向还是反馈无差别，
      但在 331Hz 处吃掉 13° 相位，是整定时最容易漏掉的一项

  PI 参数
      C(s) = Kp + Ki/s，Kp = 2.515 V/A，Ki = 5007 s^-1，零点 ωz = 317Hz

  整定结果（含滤波、含半拍采样延迟 25us）
      穿越频率  ωc = 331 Hz
      相位裕度  PM = 69.6°
      等效阻尼  ζ  = 0.85，无阻尼自然频率 291Hz
      相位账本  +90° +46.2°(零点) −50.7°(电枢588us) −13.0°(滤波111us) −3.0°(延迟)
      时域表现  1A 阶跃过冲 1.2%，2% 调节时间 1.15ms

  定点换算
      电压换算成PWM计数值：1 CCR = 12.6V / 3600 = 3.5mV
      Kp    = 2.515 V/A ÷ 3.5mV = 718.6 CCR/A = 0.7186 CCR/mA
      Ki*Ts = 5007 × 50us = 0.2504 V/A ÷ 3.5mV = 71.5 CCR/A = 0.0715 CCR/mA
      取Q12定点：Kp_Q12 = 2943，Ki_Q12 = 293
      实际 Kp = 2.5147 V/A，Ki = 5009 s^-1，与设计值偏差 < 0.05%

  不能再加大 Kp
      滤波时间常数每增加 100us，PM 降约 8°；τf 到 300us 时 PM 只剩 53°。
      Kp 每提高 10%，ωc 随之上移，滤波相位吃掉更多裕度，属于净损失。
      若将来实测 τf 变化，应按 ζ=0.8 重配 Kp，而不是微调。
==========================================================================*/
#define CL_Q			12						//定点小数位数
#define CL_KP_Q12		2943					//Kp，Q12，单位CCR/mA
#define CL_KI_Q12		293					//Ki*Ts，Q12，单位CCR/mA每拍
#define CL_DUTY_MAX		PWM_ARR					//输出上限，即满占空比
#define CL_V_PER_CCR	0.0035f					//1个PWM计数值对应的电枢电压，12.6V/3600

/*反电动势前馈开关：本工程（02C）关闭
  原因：02C 的转速是用反电动势从 CCR 反推出来的，前馈又按转速给 CCR，
        串起来就是“给电压 -> 算转速 -> 再给电压”的正反馈。
        前馈系数与估算 Ce 一致时环路增益恰为 1，标定一偏就会爬升或振荡，
        所以这条通路在没有独立测速的场合必须断开。速度环积分足以消掉稳态误差。*/
#define CL_EMF_FF_EN	0

volatile int16_t CurRefL, CurRefR;			//电流指令，mA，两轮各自独立（速度环输出或按键给定）
volatile int16_t CurActL, CurActR;			//本拍实际电流，mA
volatile int16_t CurDutyL, CurDutyR;		//本拍PI输出，CCR
volatile int16_t CurFfL, CurFfR;			//本拍反电动势前馈，CCR
volatile uint8_t CurLoopEn;					//1=闭环运行

/*================== 反电动势前馈 ==================
  电枢回路方程
      U = Ra·i + L·di/dt + Ce·n
  电流环要做的是让 i 跟上指令，可是方程右边第三项 Ce·n 会随转速变：
  同一个“1A”指令，在 0rpm 和 1200rpm 需要的电压差 10V（占满量程的 80%）。

  把前馈单独算出来、叠加到电压指令上
      U = PI + Ce·n̂     （n̂ 用实测转速，不用给定，避免指令突变时凭空多给电压）
  代入电枢方程，Ce·n 被消掉：
      Ra·i + L·di/dt = PI
  于是 PI 面对的永远只是“电阻压降 + 电感压降”，与转速无关。

  前馈的两个作用
      1. PI 的积分器不再长期偏在满行程上（1200rpm 时要顶 2878CCR，占 80%），
         给定反向时不必先把这个偏置卸掉，高速反转的制动电流不会失控
      2. 积分权限按剩余电压收缩（见 CurrentLoop_Limit），电压快用完时不再空积分

  系数换算
      Ce_out = Ce × 减速比 = 0.000905 × 9.27666 = 0.008395 V/输出轴rpm
      K_ff   = Ce_out / 3.5mV = 2.3987 CCR/rpm  →  Q12 = 9825
      定点误差 < 1 CCR（3.5mV，约 1.6mA），可以忽略
  ==================================================================*/
#if CL_EMF_FF_EN
static int32_t CL_FfQ12;					//每输出轴rpm对应的CCR，Q12
#endif

static MyPID_t PidL, PidR;					//两轮各一份PID状态（含积分累加器）

/**
  * 函    数：电流环初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：必须在ADC_CurrentInit之后调用，因为要操作已经配好的DMA1通道1
  *           优先级设为0，保证能打断TIM1的1kHz中断（按键/IMU/显示统计）
  */
void CurrentLoop_Init(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	/*两路PID的参数相同，各自独立积分器；微分项不用，Kd填0*/
	MyPID_Init(&PidL, CL_KP_Q12, CL_KI_Q12, 0, CL_DUTY_MAX, CL_Q);
	MyPID_Init(&PidR, CL_KP_Q12, CL_KI_Q12, 0, CL_DUTY_MAX, CL_Q);

	/*ADC每搬完2个通道产生一次传输完成中断，即每个PWM周期一次，20kHz*/
	DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;	//最高抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/**
  * 函    数：电流环复位
  * 参    数：无
  * 返 回 值：无
  * 说    明：清积分、指令归零，使能时调用，避免上次残留的积分直接推满占空比
  */
void CurrentLoop_Reset(void)
{
	MyPID_Reset(&PidL);
	MyPID_Reset(&PidR);
	CurRefL = 0;
	CurRefR = 0;
	CurActL = 0;
	CurActR = 0;
	CurDutyL = 0;
	CurDutyR = 0;

	SpeedEstimator_ResetSample();		//清 20kHz EMF 采样的历史（不动 PLL 锁定）
}

/**
  * 函    数：电流环使能/关闭
  * 参    数：En 1=闭环运行，0=不干预（此时电机由主循环的Motor_SetPWM控制）
  * 返 回 值：无
  */
void CurrentLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!CurLoopEn)			//只在0->1的瞬间清积分
		{
			CurrentLoop_Reset();
			CurLoopEn = 1;
		}
	}
	else
	{
		ResistanceEstimator_SetEnable(0);	//关电流环时一并关掉高频注入，避免下次误开
		CurLoopEn = 0;
		CurDutyL = 0;
		CurDutyR = 0;
	}
}


/**
  * 函    数：设置反电动势前馈系数
  * 参    数：CePerMotorRpm 反电动势系数，单位V/转子rpm，即Ce Test保存的CeSaved
  * 参    数：GearRatio      减速比
  * 返 回 值：无
  * 说    明：只有一个浮点乘法，在初始化时算好存成Q12定点，
  *           20kHz中断里只做整数乘法和移位。
  *           02C 前馈已关闭（CL_EMF_FF_EN=0），本函数保留为空，
  *           主循环照旧调用，将来要重新打开前馈只需把开关置1
  */
void CurrentLoop_SetEMF(float CePerMotorRpm, float GearRatio)
{
#if CL_EMF_FF_EN
	float CcrPerRpm = CePerMotorRpm * GearRatio / CL_V_PER_CCR;		//每输出轴rpm的CCR数

	if (CcrPerRpm < 0.0f)	{CcrPerRpm = -CcrPerRpm;}
	CL_FfQ12 = (int32_t)(CcrPerRpm * (1 << CL_Q) + 0.5f);
#else
	(void)CePerMotorRpm;						//前馈关闭，形参不使用，避免编译告警
	(void)GearRatio;
#endif
}

/**
  * 函    数：按前馈占用的电压收缩PI的积分权限
  * 参    数：p  该路PID
  * 参    数：Ff 该路前馈，CCR
  * 返 回 值：无
  * 说    明：前馈已经把大部分电压顶掉了，剩下的行程才是PI能用的。
  *           不收缩的话，高速时积分会顶在OutMaxQ上不动，等于PI失去调节能力，
  *           一旦转速回落，积分要先退回来，电流环跟不上
  */
static void CurrentLoop_Limit(MyPID_t *p, int32_t Ff)
{
	int32_t Rem = CL_DUTY_MAX - (Ff < 0 ? -Ff : Ff);

	if (Rem < 0)	{Rem = 0;}				//前馈已经占满，PI 无权可用
	p->OutMaxQ = Rem << CL_Q;
}

/**
  * 函    数：DMA1通道1传输完成中断，即电流环的20kHz节拍
  * 说    明：ADC由TIM3_TRGO(OC4REF)硬件触发，采样点固定在CNT=CCR4处，
  *           与PWM严格同相，转换耗时约3.3us，中断在周期起点之后进入。
  *           这里做：读两路电流 -> 瞬时 EMF/电阻窗口采样 -> 两路PID
  *           -> 按轮叠加500Hz注入 -> 写总CCR；40点最小二乘放到1ms后台。
  */
void DMA1_Channel1_IRQHandler(void)
{
	if (DMA_GetITStatus(DMA1_IT_TC1) != RESET)
	{
		DMA_ClearITPendingBit(DMA1_IT_TC1);

		if (CurLoopEn)
		{
			int16_t ActL = ADC_GetCurrentmA(ADC_CURRENT_LEFT);		//本拍左轮电流
			int16_t ActR = ADC_GetCurrentmA(ADC_CURRENT_RIGHT);		//本拍右轮电流（已取反，与左轮同符号）
			int32_t FfL, FfR;
			int32_t DutyL, DutyR;

			CurActL = ActL;
			CurActR = ActR;

			/* 20kHz 瞬时 EMF 采样：RC 逆滤波 + 宏定义 R/L 补偿后送 PLL；
			   4 点平均得到 5kHz 采样。CurDuty 仍是上一拍实际总 CCR。 */
			SpeedEstimator_SampleEmf(ActL, ActR, CurDutyL, CurDutyR);

			/* 高频注入测电阻：用上一拍总 CCR 配当前电流填 2ms 窗口；
			   注入方波在 PI 输出之后叠加。 */
			ResistanceEstimator_Sample(ActL, ActR, CurDutyL, CurDutyR);

			/*反电动势前馈：SpdFilt为Q4格式的输出轴rpm，先还原成整数rpm再乘系数
			  02C 关闭（见 CL_EMF_FF_EN），Ff 恒为0，电流环退化为纯PI*/
#if CL_EMF_FF_EN
			FfL = ((SpdFiltL >> 4) * CL_FfQ12) >> CL_Q;
			FfR = ((SpdFiltR >> 4) * CL_FfQ12) >> CL_Q;
#else
			FfL = 0;
			FfR = 0;
#endif
			CurFfL = (int16_t)FfL;
			CurFfR = (int16_t)FfR;

			/*PI 的权限收缩到剩余电压内，再叠加前馈*/
			CurrentLoop_Limit(&PidL, FfL);
			CurrentLoop_Limit(&PidR, FfR);

			DutyL = MyPID_Compute(&PidL, CurRefL, ActL) + FfL;
			DutyR = MyPID_Compute(&PidR, CurRefR, ActR) + FfR;

			/* 500Hz HFI 注入：MyHFI 负责方波/相位，按轮 HfiEn 决定是否叠加 */
			MyHFI_AddToDuty(HfiEnL, HfiEnR, &DutyL, &DutyR);

			/*保险：转速超过空载转速时前馈自身就会超出满量程，这里兜一下，
			  避免CCR写进超过ARR的值（PWM模式1下CCR>ARR虽是100%占空比，但负向会绕回）
			  注入后同样要限幅；RId 采样记录的是限幅后的实际CCR，饱和时也不会算错电压*/
			if (DutyL > CL_DUTY_MAX)			{DutyL = CL_DUTY_MAX;}
			else if (DutyL < -CL_DUTY_MAX)	{DutyL = -CL_DUTY_MAX;}
			if (DutyR > CL_DUTY_MAX)			{DutyR = CL_DUTY_MAX;}
			else if (DutyR < -CL_DUTY_MAX)	{DutyR = -CL_DUTY_MAX;}

			CurDutyL = (int16_t)DutyL;
			CurDutyR = (int16_t)DutyR;

			Motor_SetDuty(1, CurDutyL);
			Motor_SetDuty(2, CurDutyR);
		}
	}
}
