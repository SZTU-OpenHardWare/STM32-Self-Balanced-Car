#include "ResistanceEstimator.h"
#include "Motor.h"
#include "MyHFI.h"
#include "SpeedEstimator.h"		//HfiEnL/R：PLL 轮关闭注入，不再跑 RL 最小二乘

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
volatile int16_t RIdIppL, RIdIppR;					//2ms窗口内电流峰峰值，mA
volatile uint16_t RIdCount;							//已完成的2ms窗个数
volatile int16_t RIdMeanUL_mV, RIdMeanUR_mV;		//最近2ms窗平均端电压
volatile int16_t RIdMeanIL_mA, RIdMeanIR_mA;		//最近2ms窗平均电流

static uint8_t RIdEn;								//1=注入与估计都打开
static uint16_t RIdWarm;							//进入后的样本数，先等瞬态过去
static uint8_t RIdFill;								//当前2ms窗里的点数
static uint8_t RIdFillBuf;							//正在写的缓冲区（0/1）
static volatile uint8_t RIdReady;					//1=有一块算好的缓冲等待1ms后台处理
static volatile uint8_t RIdReadyBuf;				//已算好的缓冲区号
static int32_t RIdY1[2], RIdY2[2];					//两路电流程历史（中心差分用）
static int32_t RIdXPrev[2];							//上一次逆滤波结果，与当前结果取中点
static int32_t RIdUCarry[2];						//两路电压再延迟一拍
static int16_t RIdUBuf[2][2][HFI_PERIOD_N];			//[缓冲][通道][点]，u，mV
static int16_t RIdIBuf[2][2][HFI_PERIOD_N];			//[缓冲][通道][点]，i，mA（已逆滤波）
static int32_t RIdFiltQ8[2];						//mΩ，Q8，结果慢平滑
static uint8_t RIdFiltValid[2];						//该路是否已得到第一块合法结果

/**
  * 函    数：电阻估计模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：上电先关闭注入；真正使能由菜单进入速度/R测试页时调用
  *           ResistanceEstimator_SetEnable(1)。
  */
void ResistanceEstimator_Init(void)
{
	uint8_t c;

	MyHFI_Init();					//注入模块同时关闭，后续由 SetEnable 统一开启
	RIdEn = 0;
	RIdReady = 0;
	RIdReadyBuf = 0;
	RIdCount = 0;
	RIdL_mOhm = -1;
	RIdR_mOhm = -1;
	RIdIppL = 0;
	RIdIppR = 0;
	RIdMeanUL_mV = 0;
	RIdMeanUR_mV = 0;
	RIdMeanIL_mA = 0;
	RIdMeanIR_mA = 0;

	for (c = 0; c < 2; c ++)
	{
		RIdFiltQ8[c] = 0;
		RIdFiltValid[c] = 0;
	}
}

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
static void ResistanceEstimator_ProcessChannel(uint8_t c, const int16_t *UBuf,
                                               const int16_t *IBuf,
                                               int32_t SumU, int32_t SumI, int16_t Ipp)
{
	int32_t n;
	int32_t iPrev, iCur, iNext, uCur, di, Ldi, Lq8;
	int64_t Num = 0, Den = 0;
	int32_t Rm;

	Lq8 = (c == 0) ? RID_L_Q8_L : RID_L_Q8_R;
	for (n = 1; n < HFI_PERIOD_N - 1; n ++)
	{
		iPrev = HFI_PERIOD_N * (int32_t)IBuf[n - 1] - SumI;
		iCur  = HFI_PERIOD_N * (int32_t)IBuf[n]     - SumI;
		iNext = HFI_PERIOD_N * (int32_t)IBuf[n + 1] - SumI;
		uCur  = HFI_PERIOD_N * (int32_t)UBuf[n]     - SumU;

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
static void ResistanceEstimator_ProcessBlock(uint8_t Buf)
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

	for (n = 0; n < HFI_PERIOD_N; n ++)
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

	/* PLL 模式那一轮的 500Hz 注入已关闭，I/q 中基本没有 500Hz 激励，
	   RL 最小二乘的 Den 很小，结果本来也不会更新；跳过它可省掉
	   64位除法和两遍 40 点循环，给 TIM1 2ms 中断留执行余量。
	   2ms 平均 U/I 仍在下面计算，HfEmf/PLL 粗估不受影响。 */
	if (HfiEnL)	{ResistanceEstimator_ProcessChannel(0, UBufL, IBufL, SumUL, SumIL, IppL);}
	if (HfiEnR)	{ResistanceEstimator_ProcessChannel(1, UBufR, IBufR, SumUR, SumIR, IppR);}

	/* 2ms 同步平均正好覆盖一个注入周期，供 SpeedEstimator 计算 EMF 速度 */
	RIdMeanUL_mV = (int16_t)(SumUL / HFI_PERIOD_N);
	RIdMeanUR_mV = (int16_t)(SumUR / HFI_PERIOD_N);
	RIdMeanIL_mA = (int16_t)(SumIL / HFI_PERIOD_N);
	RIdMeanIR_mA = (int16_t)(SumIR / HFI_PERIOD_N);

	if (RIdCount < 65535)	{RIdCount ++;}
}

/**
  * 函    数：1ms后台处理电阻最小二乘
  * 参    数：无
  * 返 回 值：1=本拍处理完一个新的2ms窗口，0=无新窗口
  * 说    明：由TIM1的1ms中断调用。20kHz只做定点乘加和写缓冲，
  *           40点RL最小二乘约需几十微秒，放到20kHz中断里会挤占50µs的电流环节拍，
  *           因此这里用双缓冲：20k攒满一块置RIdReady，1ms取走计算。
  */
uint8_t ResistanceEstimator_BackgroundTask(void)
{
	uint8_t Buf;

	if (!RIdEn)			{return 0;}
	if (!RIdReady)		{return 0;}

	Buf = RIdReadyBuf;	//先取缓冲区号
	RIdReady = 0;		//再清标志：此后20k可以放心把下一块放进另一个缓冲
	ResistanceEstimator_ProcessBlock(Buf);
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
void ResistanceEstimator_Sample(int16_t ActL, int16_t ActR,
                                int16_t PrevDutyL, int16_t PrevDutyR)
{
	int32_t UseL = RIdUCarry[0];
	int32_t UseR = RIdUCarry[1];
	int32_t xL = 0, xR = 0;
	int16_t uL, uR;

	if (!RIdEn)		{return;}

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
		if (RIdFill >= HFI_PERIOD_N)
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
void ResistanceEstimator_SetEnable(uint8_t En)
{
	uint8_t c;

	if (En)
	{
		RIdWarm = 0;
		RIdFill = 0;
		RIdFillBuf = 0;
		RIdReady = 0;
		RIdReadyBuf = 0;
		RIdCount = 0;
		RIdL_mOhm = -1;
		RIdR_mOhm = -1;
		RIdIppL = 0;
		RIdIppR = 0;
		RIdMeanUL_mV = 0;
		RIdMeanUR_mV = 0;
		RIdMeanIL_mA = 0;
		RIdMeanIR_mA = 0;

		for (c = 0; c < 2; c ++)
		{
			RIdY1[c] = 0;
			RIdY2[c] = 0;
			RIdXPrev[c] = 0;
			RIdUCarry[c] = 0;
			RIdFiltQ8[c] = 0;
			RIdFiltValid[c] = 0;
		}

		MyHFI_SetEnable(1);		//注入与估计同时打开，注入相位从0开始
		RIdEn = 1;				//初始化完最后再打开，避免20k中断看到半初始化状态
	}
	else
	{
		RIdEn = 0;
		MyHFI_SetEnable(0);
		RIdReady = 0;			//丢掉还没处理的块，防止下次打开时误用旧数据
	}
}
