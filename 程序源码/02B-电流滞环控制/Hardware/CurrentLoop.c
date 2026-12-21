#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "ADC.h"
#include "Motor.h"
#include "CurrentLoop.h"

/*================== 电流滞环（Bang-Bang）控制 ==================
  本分支把电流环从 PI 改成滞环控制，其余功能全部保留：
  速度环接口（CurRefL/R）、EMF 系数计算（供 OLED 显示）、使能/复位、
  48kHz 节拍（DMA1 通道 1 传输完成中断）、Motor_SetDuty 输出。

  控制律（每个 PWM 周期判一次，48kHz）
      Err = CurRef - CurAct
      Err > +h/2    -> 正向满压，Duty = +CL_DUTY_MAX
      Err < -h/2    -> 反向满压，Duty = -CL_DUTY_MAX
      |Err| <= h/2  -> 保持上一拍状态
      最后一条就是“滞环”：输出只取两个值，靠状态记忆避免在阈值附近来回抖。

  环宽
      h = CL_HYST_MA = 20mA，上限 = CurRef + 10mA，下限 = CurRef - 10mA，
      与转速、电流大小无关，恒定。

  零指令保护
      |CurRef| < h/2 时直接给 0（不驱动）。否则 CurRef=0、Act=0 时误差落在
      带内，会保持上一拍的满压状态，把电流推到几百 mA 再翻回来，
      表现为停车时电机持续嗡嗡响。

  为什么不再需要 PI 的积分和反电动势前馈
      滞环是“无差”结构：电流一越界就翻向，稳态误差被环宽钳住，
      不需要积分器消静差。反电动势只改变电流上升/下降的斜率，
      也就只改变开关频率，不改变平均值，所以前馈在这里没有作用点。
      CL_FfQ12 仍然照算，只用于 OLED 显示当前反电动势占空比。

  必须知道的物理限制（重要）
      满压时 di/dt = 12.6V / 1.264mH ≈ 10mA/us，一个 20.8us 的 PWM 周期
      最多能变约 208mA。环宽 20mA 仍比这个单拍变化量小一个量级，
      所以 48kHz 采样下真正能守住的不是 20mA，而是 ±(单拍变化量/2)、
      约 ±104mA 的极限环：电流呈 4~5kHz 三角波，平均值仍准确跟随指令。

      想把纹波真正压到 20mA 量级，把 CL_HYST_STEP 从 0 改成正数：
      占空比不再是 0/满量程，而是 Ff ± CL_HYST_STEP（Ff 为反电动势
      对应的稳态占空比），单拍电流变化约为 Step×0.1385 mA。
      取 144（约 9.6% 占空比）即约 20mA/拍，20mA 环宽才守得住。
  ==================================================================*/
#define CL_HYST_MA		1						//滞环总宽度，mA
#define CL_HYST_HALF	(CL_HYST_MA / 2)		//半宽，即上下限到指令的距离
#define CL_HYST_STEP	0						//0=满压bang-bang；非0=占空比限幅版，单位CCR
#define CL_DUTY_MAX		PWM_ARR					//输出上限，即满占空比
#define CL_V_PER_CCR	(12.6f / PWM_ARR)		//1个PWM计数值对应的电枢电压，跟PWM_ARR自动同步
#define CL_Q			12

volatile int16_t CurRefL, CurRefR;			//电流指令，mA，两轮各自独立（速度环输出或按键给定）
volatile int16_t CurActL, CurActR;			//本拍实际电流，mA
volatile int16_t CurDutyL, CurDutyR;		//本拍输出，CCR（滞环下只有 0、±满量程三种取值）
volatile int16_t CurFfL, CurFfR;			//本拍反电动势对应占空比，CCR，仅用于显示
volatile uint8_t CurLoopEn;					//1=闭环运行

/*反电动势系数：Ce_out / 3.5mV，Q12，单位CCR/输出轴rpm
  滞环控制本身不用它，保留是为了OLED上仍能看反电动势占空比*/
static int32_t CL_FfQ12;

/*滞环状态：+1=上一拍在正向驱动，-1=上一拍在反向驱动
  这就是滞环的“记忆”，误差落在带内时输出沿用这个状态*/
static int8_t HystDirL = 1, HystDirR = 1;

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
  * 说    明：指令归零、滞环状态置正向。正向初值配合零指令保护，
  *           上电后不会先反冲一下
  */
void CurrentLoop_Reset(void)
{
	HystDirL = 1;
	HystDirR = 1;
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
		if (!CurLoopEn)			//只在0->1的瞬间复位状态
		{
			CurrentLoop_Reset();
			CurLoopEn = 1;
		}
	}
	else
	{
		CurLoopEn = 0;
		CurDutyL = 0;
		CurDutyR = 0;
	}
}


/**
  * 函    数：设置反电动势系数（滞环下只用于显示）
  * 参    数：CePerMotorRpm 反电动势系数，单位V/转子rpm，即Ce Test保存的CeSaved
  * 参    数：GearRatio      减速比
  * 返 回 值：无
  * 说    明：只有一个浮点乘法，在初始化时算好存成Q12定点，
  *           20kHz中断里只做整数乘法和移位
  */
void CurrentLoop_SetEMF(float CePerMotorRpm, float GearRatio)
{
	float CcrPerRpm = CePerMotorRpm * GearRatio / CL_V_PER_CCR;		//每输出轴rpm的CCR数

	if (CcrPerRpm < 0.0f)	{CcrPerRpm = -CcrPerRpm;}
	CL_FfQ12 = (int32_t)(CcrPerRpm * (1 << CL_Q) + 0.5f);
}

/**
  * 函    数：单路滞环判决
  * 参    数：Ref/Act 指令与实际值，mA
  * 参    数：Dir     该路滞环状态指针，带内保持用
  * 参    数：Ff      反电动势占空比，CCR（仅 CL_HYST_STEP 非 0 时使用）
  * 返 回 值：本拍应写入的CCR
  * 说    明：三个分支就是完整控制律，没有乘除、没有积分，20kHz下开销远小于1us
  */
static int16_t CurrentLoop_Hyst(int16_t Ref, int16_t Act, int8_t *Dir, int32_t Ff)
{
	int16_t Err = (int16_t)(Ref - Act);
	int32_t Duty;

	if (Err > CL_HYST_HALF)				//低于下限：往正方向推
	{
		*Dir = 1;
	}
	else if (Err < -CL_HYST_HALF)		//高于上限：往负方向推
	{
		*Dir = -1;
	}
	/*落在带内：*Dir 不动，输出沿用上一拍，这就是滞环记忆*/

	if (Ref <= CL_HYST_HALF && Ref >= -CL_HYST_HALF)	//零指令保护，避免原地抖
	{
		*Dir = (Ref >= 0) ? 1 : -1;
		return 0;
	}

#if CL_HYST_STEP == 0
	Duty = (*Dir > 0) ? CL_DUTY_MAX : -CL_DUTY_MAX;			//满压bang-bang
#else
	Duty = Ff + (*Dir > 0 ? CL_HYST_STEP : -CL_HYST_STEP);	//占空比限幅版
	if (Duty > CL_DUTY_MAX)			{Duty = CL_DUTY_MAX;}
	else if (Duty < -CL_DUTY_MAX)	{Duty = -CL_DUTY_MAX;}
#endif

	return (int16_t)Duty;
}

/**
  * 函    数：DMA1通道1传输完成中断，即电流环的20kHz节拍
  * 说    明：ADC由TIM3_TRGO(OC4REF)硬件触发，采样点固定在CNT=CCR4处，
  *           与PWM严格同相，转换耗时约3.3us，中断在周期中点之后进入。
  *           这里只做：读两路电流 -> 两路滞环判决 -> 写CCR，不放任何浮点与外设等待。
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

			CurActL = ActL;
			CurActR = ActR;

			/*反电动势占空比：SpdFilt为Q4格式的输出轴rpm，先还原成整数rpm再乘系数
			  滞环输出不用它，只刷新给OLED看*/
			CurFfL = (int16_t)(((SpdFiltL >> 4) * CL_FfQ12) >> CL_Q);
			CurFfR = (int16_t)(((SpdFiltR >> 4) * CL_FfQ12) >> CL_Q);

			CurDutyL = CurrentLoop_Hyst(CurRefL, ActL, &HystDirL, CurFfL);
			CurDutyR = CurrentLoop_Hyst(CurRefR, ActR, &HystDirR, CurFfR);

			Motor_SetDuty(1, CurDutyL);
			Motor_SetDuty(2, CurDutyR);
		}
	}
}
