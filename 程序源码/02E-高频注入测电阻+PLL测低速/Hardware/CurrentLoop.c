#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "ADC.h"
#include "Motor.h"
#include "MyPID.h"
#include "CurrentLoop.h"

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

/*================== 高频注入法测电阻（500Hz，±360CCR） ==================
   与 04-系统建模/高频注入法测电阻_笔记.md 第13节对应，固件里全部用定点：

       实际总CCR(上一拍,含PI+注入) --*3.5mV--> u
       ADC电流 --中心差分 RC逆滤波(1+τs)--> i
       u/i 在40点(2ms)内去均值 --RL最小二乘--> R = Σi·(u−L·di/dt)/Σi²

   对齐关系很重要：
       y[n] 是第 n 个PWM周期开始时采到的电流，由上一周期施加的 u[n-1] 产生；
       中心逆滤波 x[n] 需要 y[n+1]，所以本ISR里算出来的是 x[n-1]；
       u 是区间平均，因此电流也必须用同一区间两端的平均：
           i_mid[n-1] = (x[n-2] + x[n-1]) / 2，配 u[n-2]。
       直接拿端点 x[n-1] 配 u[n-2] 会差半拍，500Hz下R偏高约17%（平均模型仿真2.506Ω）。
   注入相位、40点窗口都由同一个20kHz节拍推进，周期严格 40 点。
   20kHz中断只做RC逆滤波/填缓冲；40点RL最小二乘放到TIM1的1ms中断，
   用双缓冲交接，避免几十微秒的LS把50µs的电流环节拍挤爆。
   ======================================================================*/
#define RID_TAU_Q10		1024					//τ/(2Ts)=100us/100us，Q10（1k×100nF 实测；111us 是悲观值）
#define RID_L_Q8_L		((EMF_L_UH_L * 256 + 50) / 100)	//左轮 L/(2Ts) 转成 mV/(mA)，Q8
#define RID_L_Q8_R		((EMF_L_UH_R * 256 + 50) / 100)	//右轮 L/(2Ts) 转成 mV/(mA)，Q8
#define RID_MIN_DEN		100000000LL				//Σi40²门限，约对应50mA rms交流
#define RID_MIN_MOHM	100						//合法R下限 0.1Ω
#define RID_MAX_MOHM	20000					//合法R上限 20Ω

volatile int16_t RIdL_mOhm = -1, RIdR_mOhm = -1;	//估计电阻，mΩ，-1=未出结果
volatile int16_t RIdRawL_mOhm = -1, RIdRawR_mOhm = -1;	//未经16ms平滑的2ms原始R
volatile int16_t RIdIppL, RIdIppR;					//2ms窗口内电流峰峰值，mA
volatile uint16_t RIdCount;							//已完成的2ms窗个数

static uint8_t RIdEn;								//1=注入与估计都打开
static uint8_t RIdPhase;							//0~39，500Hz方波相位
static uint16_t RIdWarm;							//进入后的样本数，先等瞬态过去
static uint8_t RIdFill;								//当前2ms窗里的点数
static uint8_t RIdFillBuf;							//正在写的缓冲区（0/1）
static volatile uint8_t RIdReady;					//1=有一块算好的缓冲等待1ms后台处理
static volatile uint8_t RIdReadyBuf;				//已算好的缓冲区号
static int32_t RIdY1[2], RIdY2[2];					//两路电流程历史（中心差分用）
static int32_t RIdXPrev[2];							//上一次逆滤波结果，与当前结果取中点
static int32_t RIdUCarry[2];						//两路电压再延迟一拍
static int16_t RIdUBuf[2][2][RID_PERIOD_N];			//[缓冲][通道][点]，u，mV
static int16_t RIdIBuf[2][2][RID_PERIOD_N];			//[缓冲][通道][点]，i，mA（已逆滤波）
static int32_t RIdFiltQ8[2];						//mA，Q8，结果慢平滑
static uint8_t RIdFiltValid[2];						//该路是否已得到第一块合法结果

/**
  * 函    数：双路电阻估计的2ms最小二乘
  * 参    数：c      0=左，1=右
  * 参    数：SumU   窗内u之和，mV
  * 参    数：SumI   窗内i之和，mA
  * 参    数：Ipp    窗内i峰峰值，mA
  * 返 回 值：无
  * 说    明：用 40×(u−mean) 的好处是均值扣除完全精确，不用先除以40；
  *           分子分母都放大40倍，比值仍是Ω。L项系数不变。
  */
static void RId_ProcessChannel(uint8_t c, const int16_t *UBuf, const int16_t *IBuf,
                               int32_t SumU, int32_t SumI, int16_t Ipp)
{
	int32_t n;
	int32_t iPrev, iCur, iNext, uCur, di, Ldi, Lq8;
	int64_t Num = 0, Den = 0;
	int32_t Rm;

	Lq8 = (c == 0) ? RID_L_Q8_L : RID_L_Q8_R;
	for (n = 1; n < RID_PERIOD_N - 1; n ++)
	{
		iPrev = RID_PERIOD_N * (int32_t)IBuf[n - 1] - SumI;
		iCur  = RID_PERIOD_N * (int32_t)IBuf[n]     - SumI;
		iNext = RID_PERIOD_N * (int32_t)IBuf[n + 1] - SumI;
		uCur  = RID_PERIOD_N * (int32_t)UBuf[n]     - SumU;

		di = iNext - iPrev;								//中心差分，2Ts
		Ldi = (int32_t)(((int64_t)Lq8 * di) >> 8);		//L·di/dt，mV
		Num += (int64_t)iCur * (uCur - Ldi);
		Den += (int64_t)iCur * iCur;
	}

	if (c == 0)	{RIdIppL = Ipp;}
	else		{RIdIppR = Ipp;}

	if (Den > RID_MIN_DEN)
	{
		Rm = (int32_t)((Num * 1000) / Den);				//Ω -> mΩ

		if (Rm > RID_MIN_MOHM && Rm < RID_MAX_MOHM)
		{
			/*保存未经平滑的原始结果，PLL用交流分量时从这里取；EMF仍用下面的平滑值*/
			if (c == 0)	{RIdRawL_mOhm = (int16_t)Rm;}
			else		{RIdRawR_mOhm = (int16_t)Rm;}

			if (!RIdFiltValid[c])
			{
				RIdFiltQ8[c] = Rm << 8;					//第一块直接作为初值
				RIdFiltValid[c] = 1;
			}
			else
			{
				RIdFiltQ8[c] += ((Rm << 8) - RIdFiltQ8[c]) / 8;	//一拍 2ms，τ≈16ms
			}

			Rm = (RIdFiltQ8[c] + 128) >> 8;
			if (Rm < 0)		{Rm = 0;}
			if (Rm > 32767)	{Rm = 32767;}

			if (c == 0)	{RIdL_mOhm = (int16_t)Rm;}
			else		{RIdR_mOhm = (int16_t)Rm;}
		}
	}
}

/**
  * 函    数：处理一个40点（2ms）窗口，两路同时结算
  * 参    数：Buf 已攒满的缓冲区号（0/1）
  * 返 回 值：无
  */
static void RId_ProcessBlock(uint8_t Buf)
{
	uint8_t n;
	int32_t SumUL = 0, SumUR = 0, SumIL = 0, SumIR = 0;
	int32_t MinIL = 32767, MaxIL = -32768;
	int32_t MinIR = 32767, MaxIR = -32768;
	int32_t iL, iR;
	int16_t IppL, IppR;
	const int16_t *UBufL = RIdUBuf[Buf][0];
	const int16_t *UBufR = RIdUBuf[Buf][1];
	const int16_t *IBufL = RIdIBuf[Buf][0];
	const int16_t *IBufR = RIdIBuf[Buf][1];

	/*本块开始先置无效，只有该通道 Rm 合法时才写入新原始值*/
	RIdRawL_mOhm = -1;
	RIdRawR_mOhm = -1;

	for (n = 0; n < RID_PERIOD_N; n ++)
	{
		SumUL += (int32_t)UBufL[n];
		SumUR += (int32_t)UBufR[n];
		SumIL += (int32_t)IBufL[n];
		SumIR += (int32_t)IBufR[n];

		iL = (int32_t)IBufL[n];
		iR = (int32_t)IBufR[n];
		if (iL < MinIL)	{MinIL = iL;}
		if (iL > MaxIL)	{MaxIL = iL;}
		if (iR < MinIR)	{MinIR = iR;}
		if (iR > MaxIR)	{MaxIR = iR;}
	}

	IppL = (int16_t)(MaxIL - MinIL);
	IppR = (int16_t)(MaxIR - MinIR);

	RId_ProcessChannel(0, UBufL, IBufL, SumUL, SumIL, IppL);
	RId_ProcessChannel(1, UBufR, IBufR, SumUR, SumIR, IppR);

	/*2ms(500Hz) 同步平均正好覆盖一个注入周期；用平均端电压/电流和刚修正的R
	  更新反电动势转速。速度环用的是这个值，注入交流分量已被平均掉。*/
	GetSpeed_FromEMF_Avg(1, (int16_t)(SumUL / RID_PERIOD_N),
	                        (int16_t)(SumIL / RID_PERIOD_N), RIdL_mOhm);
	GetSpeed_FromEMF_Avg(2, (int16_t)(SumUR / RID_PERIOD_N),
	                        (int16_t)(SumIR / RID_PERIOD_N), RIdR_mOhm);

	if (RIdCount < 65535)	{RIdCount ++;}
}

/**
  * 函    数：1ms后台处理电阻最小二乘
  * 参    数：无
  * 返 回 值：1=本次处理了一个新2ms块，0=无新块
  * 说    明：由TIM1的1ms中断调用。20kHz只做定点乘加和写缓冲，
  * 40点RL最小二乘约需几十微秒，放到20kHz中断里会挤占50µs的电流环节拍，
  * 因此这里用双缓冲：20k攒满一块置RIdReady，1ms取走计算。
  */
uint8_t RId_BackgroundTask(void)
{
	uint8_t Buf;

	if (!RIdEn)			{return 0;}
	if (!RIdReady)		{return 0;}

	Buf = RIdReadyBuf;	//先取缓冲区号
	RIdReady = 0;		//再清标志：此后20k可以放心把下一块放进另一个缓冲
	RId_ProcessBlock(Buf);
	return 1;
}

/**
  * 函    数：每个20kHz采样调用一次：电流RC逆滤波 + 窗口填充
  * 参    数：ActL/ActR        本拍电流，mA
  * 参    数：PrevDutyL/PrevDutyR 上一拍实际写入的总CCR（含PI+注入）
  * 返 回 值：无
  * 说    明：内部比采样再晚两拍，用 u[n-2] 配区间中点 (x[n-2]+x[n-1])/2；
  *           进入后的前 RID_WARM_SAMPLES 个点只更新历史、不参与估计。
  */
static void RId_Sample(int16_t ActL, int16_t ActR, int16_t PrevDutyL, int16_t PrevDutyR)
{
	int32_t UseL = RIdUCarry[0];
	int32_t UseR = RIdUCarry[1];
	int32_t xL = 0, xR = 0;
	int16_t uL, uR;

	RIdUCarry[0] = PrevDutyL;
	RIdUCarry[1] = PrevDutyR;

	if (RIdWarm >= 2)							//至少攒够 y[n-2],y[n-1],y[n]
	{
		xL = RIdY1[0] + ((RID_TAU_Q10 * ((int32_t)ActL - RIdY2[0]) + 512) >> 10);
		xR = RIdY1[1] + ((RID_TAU_Q10 * ((int32_t)ActR - RIdY2[1]) + 512) >> 10);
	}

	RIdY2[0] = RIdY1[0];
	RIdY1[0] = ActL;
	RIdY2[1] = RIdY1[1];
	RIdY1[1] = ActR;

	if (RIdWarm >= RID_WARM_SAMPLES)
	{
		uL = (int16_t)((UseL * 7) / 2);			//1CCR=3.5mV
		uR = (int16_t)((UseR * 7) / 2);

		RIdUBuf[RIdFillBuf][0][RIdFill] = uL;
		RIdUBuf[RIdFillBuf][1][RIdFill] = uR;
		RIdIBuf[RIdFillBuf][0][RIdFill] = (int16_t)((RIdXPrev[0] + xL) >> 1);
		RIdIBuf[RIdFillBuf][1][RIdFill] = (int16_t)((RIdXPrev[1] + xR) >> 1);

		RIdXPrev[0] = xL;
		RIdXPrev[1] = xR;

		RIdFill ++;
		if (RIdFill >= RID_PERIOD_N)
		{
			/*本块攒满，交给1ms后台；若上一块还没被取走就丢掉这一块，
			  保证正在被计算的缓冲区不会被20kHz中断覆盖*/
			if (!RIdReady)
			{
				RIdReadyBuf = RIdFillBuf;
				RIdReady = 1;
				RIdFillBuf ^= 1;
			}
			RIdFill = 0;
		}
	}
	else if (RIdWarm >= 2)
	{
		RIdXPrev[0] = xL;
		RIdXPrev[1] = xR;
	}

	if (RIdWarm < RID_WARM_SAMPLES)	{RIdWarm ++;}
}

/**
  * 函    数：高频注入测电阻使能/关闭
  * 参    数：En 1=开注入并开始估计，0=关掉注入（估计状态保留到下次打开）
  * 返 回 值：无
  * 说    明：必须在电流环使能后调用。打开时先复位历史、填满20ms再开始出数。
  */
void RId_SetEnable(uint8_t En)
{
	uint8_t c;

	if (En)
	{
		RIdPhase = 0;
		RIdWarm = 0;
		RIdFill = 0;
		RIdFillBuf = 0;
		RIdReady = 0;
		RIdReadyBuf = 0;
		RIdCount = 0;
		RIdL_mOhm = -1;
		RIdR_mOhm = -1;
		RIdRawL_mOhm = -1;
		RIdRawR_mOhm = -1;
		RIdIppL = 0;
		RIdIppR = 0;

		for (c = 0; c < 2; c ++)
		{
			RIdY1[c] = 0;
			RIdY2[c] = 0;
			RIdXPrev[c] = 0;
			RIdUCarry[c] = 0;
			RIdFiltQ8[c] = 0;
			RIdFiltValid[c] = 0;
		}

		RIdEn = 1;				//初始化完最后再打开，避免20k中断看到半初始化状态
	}
	else
	{
		RIdEn = 0;
		RIdPhase = 0;
		RIdReady = 0;			//丢掉还没处理的块，防止下次打开时误用旧数据
	}
}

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
		RId_SetEnable(0);				//关电流环时一并关掉高频注入，避免下次误开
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
  *           这里做：读两路电流 -> 填电阻估计缓冲/加500Hz注入 -> 两路PID -> 写总CCR；
  *           40点最小二乘已放到1ms后台，这里不放浮点与外设等待。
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
			int32_t InjL = 0, InjR = 0;
			int32_t DutyL, DutyR;

			CurActL = ActL;
			CurActR = ActR;

			/*高频注入测电阻：先拿“上一拍实际总CCR”去配当前电流，
			  再把本拍的500Hz方波叠到PI输出上。CurDuty在这段之后才会被覆盖，
			  所以这里读到的正是上一拍写进定时器的总CCR（PI+注入）。*/
			if (RIdEn)
			{
				RId_Sample(ActL, ActR, CurDutyL, CurDutyR);

				if (RIdPhase < (RID_PERIOD_N / 2))
				{
					InjL = RID_INJ_CCR;
					InjR = RID_INJ_CCR;
				}
				else
				{
					InjL = -RID_INJ_CCR;
					InjR = -RID_INJ_CCR;
				}
				RIdPhase ++;
				if (RIdPhase >= RID_PERIOD_N)	{RIdPhase = 0;}
			}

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

			DutyL = MyPID_Compute(&PidL, CurRefL, ActL) + FfL + InjL;
			DutyR = MyPID_Compute(&PidR, CurRefR, ActR) + FfR + InjR;

			/*保险：转速超过空载转速时前馈自身就会超出满量程，这里兜一下，
			  避免CCR写进超过ARR的值（PWM模式1下CCR>ARR虽是100%占空比，但负向会绕回）
			  注入后同样要限幅；RId_Sample记录的是限幅后的实际CCR，饱和时也不会算错电压*/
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
