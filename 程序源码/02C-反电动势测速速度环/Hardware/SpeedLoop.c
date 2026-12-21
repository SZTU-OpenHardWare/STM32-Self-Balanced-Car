#include "stm32f10x.h"                  // Device header
#include "MyPID.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "Motor.h"                      //取 EmfSpdL/EmfSpdR 做融合的快通道

/*========== 速度环：反电动势+编码器互补测速 + PI，输出即电流环目标 ==========
  一、环路结构
      速度环 50ms 一拍 -> 输出 CurRefL/CurRefR（mA） -> 20kHz 电流环跟踪 -> PWM
      两轮各一套 PI，积分器各自独立，一个轮子受阻不会拖另一个。

  二、测速：两种方法互补，编码器做绝对基准
      反电动势：n = (U - I·Ra)/Ce，U 由本路 CCR 按母线电压换算，Ra/Ce 取自 Motor.h
                的 EMF_RA_MOHM_L/R 与 EMF_CE_UV_PER_RPM_L/R（两轮各一组）。1ms 就有新值，延迟小；但 Ra、Ce 的标定误差、MOS 压降、
                温漂都以“慢偏置”的形式进结果，稳态读数会整体偏几十 rpm 且随时间漂。
      编码器：  50ms 窗口计数，等效延迟约半窗 25ms，分辨 2.94rpm/计数；
                但没有偏置，长时间跑不会漂。
      两者用一条慢速 PI 对齐（EMF 高通 + 编码器低通，即互补滤波）：

          e  = n_enc − n̂ ,      n̂ = n_emf + b + Kp·e ,      ḃ = e / Ti

      · EMF 值在 1ms 中断里做 8ms 一阶低通（SpeedLoop_FilterTick），压掉开关纹波和
        PI 抖动；滤波后噪声与编码器量化相当，正好当快通道用。
      · P（Kp=1/8）只作用在本拍输出上、不进状态：压住起步和突变时的瞬时偏差，
        误差归零时它自己消失，不会攒成永久偏移。
      · I（Ti=1.6s = 32 拍）是唯一能把稳态误差磨到 0 的环节：只要 e≠0 积分就在动。
        所以**融合值与编码器的稳态误差严格为 0**，残差只剩编码器自身的量化
        （2.94rpm/计数，均摊 ±1.47rpm）。
        固定权重 α 的写法做不到这一点——残留就是 α×(EMF偏置)，α 越大残差越大。
      · 积分器带余数：直接写 b += e/32 时 |e|<2rpm 会被整除成 0，积分器提前停住，
        残留最多 2rpm；把余数留到下一拍继续用，收敛分辨率降到 1/16rpm。
      · 静止死区只对“编码器本拍 0 计数”生效：此时编码器本来就该读 0，不构成误差；
        行进中哪怕只有 1 个计数（2.94rpm）也照实报，不会在低速段凭空造出稳态差。

  三、与 02 的关系
      02 只用编码器：转速没有偏置，但 50ms 窗口 + 半窗延迟，速度环相位最紧。
      本工程把 EMF 的实时性借过来，编码器只负责“慢慢纠正长期偏差”，
      等效于给速度环换了一个又快又不漂的传感器。

  四、低速的局限
      U - I·Ra 在低速时是两个大数相减：I·Ra 能占掉端电压的绝大部分，
      Ra 偏 10%、1A 电流就是 0.2V 误差，折到转速上几十 rpm。
      融合后这一项由编码器按 1.6s 的时间常数慢修，**静态偏差会被磨掉**，
      但“由电流引起的瞬时误差”（δRa·I/Ce，1A 约 20rpm）不在偏置跟踪的带宽内，
      只能靠标定 Ra 减小。静止和大电流堵转时仍不要相信 EMF 单点值。

  五、前馈已关闭
      电流环里那条反电动势前馈（CurrentLoop 的 CL_EMF_FF_EN）在本方案关掉。
      原因：前馈按转速给电压，而 EMF 又是从电压反推出来的，两者一串就成了
      “给电压 -> 算转速 -> 再给电压”的正反馈通路。速度环本身有积分，
      可以自己把稳态误差做掉，不需要这条前馈。

  六、整定（ζ=0.707，ωn=2 rad/s，与 02 相同）
      Kp = 2ζωn/A = 2×0.707×2/1.280 = 2.209 mA/rpm      -> Q12 = 9048
      Ki = ωn²/A  = 4/1.280        = 3.125 mA/(rpm·s)
      Ki·Ts = 3.125×0.05 = 0.15625 mA/rpm 每拍           -> Q12 = 640
      本工程取 Kp = 10000（2.44 mA/rpm，比设计值略大）、Ki·Ts = 640（设计值）：
      融合后转速噪声比纯 EMF 小得多，Kp 放大一点不会把噪声推进电流指令。
      注意：速度环必须跑在 50ms 节拍上——Ti=1.6s、编码器窗口、上面的 Ki·Ts 全都按
      50ms 折算；若把节拍改成 10ms，Ki·Ts 要除以 5，否则积分强 5 倍。
      （2026-12-12 之前 main.c 就是 10ms 节拍、Ki·Ts=300，等于 1500/50ms，积分偏大。）

  七、输出限幅
      ±CL_REF_MAX(1200mA)，与电流环指令上限一致，MyPID 内部已按此限幅。
  ======================================================================*/
#define SL_Q			12						//速度环系数的定点小数位数
#define SL_KP_Q12		5000					//Kp，Q12，单位mA/rpm
#define SL_KI_Q12		640					    //Ki*Ts，Q12，单位mA/rpm每拍（Ts=50ms）
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

#define SL_FILT_SHIFT	3						//反电动势估算的平滑系数，1/8，即τ=8ms
#define SL_FUSE_KP_SHIFT	3					//融合P系数 1/8（Kp=0.125），只压瞬态，不进状态
#define SL_FUSE_TI_SHIFT	5					//融合I的时间常数 2^5×50ms=1.6s，每拍修正误差的1/32
#define SL_FUSE_DB		3						//静止死区，rpm：仅当编码器本拍0计数时把±3rpm归零
#define SL_FUSE_BIAS_MAX	150					//偏置限幅，rpm，EMF标定偏太多也不让融合值被拖走


volatile int16_t SpdActL, SpdActR;			//实测转速（融合后），输出轴rpm（1LSB=1rpm），50ms刷新
volatile int16_t EncSpdL, EncSpdR;			//编码器测速，输出轴rpm，融合的绝对基准，另留一份给示波
volatile int16_t SpdRefL, SpdRefR;
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的反电动势转速，Q4（1/16 rpm），融合快通道
volatile uint8_t SpdLoopEn;					//1=速度环运行，输出写电流环目标；0=不干预

static MyPID_t PidSpdL, PidSpdR;			//两轮各一份速度PI状态
static int32_t SpdBiasL, SpdBiasR;			//Q4，EMF 相对编码器的慢偏置 b，互补滤波的积分状态
static int32_t SpdRemL, SpdRemR;			//Q4，积分器的余数（0~31），保证 |e| 很小时也继续磨

/**
  * 函    数：速度环初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：清变量与积分器；上电后第一拍融合就会写入真实值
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
	SpdBiasL = 0;
	SpdBiasR = 0;
	SpdRemL = 0;
	SpdRemR = 0;
}

/**
  * 函    数：速度环使能/关闭
  * 参    数：En 1=速度环接管电流指令，0=放手（电流指令由主循环按键给出）
  * 返 回 值：无
  * 说    明：0->1 的瞬间清积分，并把 EMF 平滑值锚到当前实测值、偏置清零，
  *           否则上次残留的积分或偏置会直接推一个电流出去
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
			SpdBiasL = 0;
			SpdBiasR = 0;
			SpdRemL = 0;
			SpdRemR = 0;
			SpdLoopEn = 1;
		}
	}
	else
	{
		SpdLoopEn = 0;
	}
}

/**
  * 函    数：测速互补融合，每50ms一次
  * 参    数：EncL / EncR 编码器这50ms的增量（计数）
  * 返 回 值：无
  * 说    明：EMF 走快通道（1ms 估算 + 8ms 低通，实时但会慢漂），
  *           编码器做绝对基准（50ms 窗口，粗但不漂）。见文件头第二节。
  *
  *           e = n_enc − n̂ ，  n̂ = n_emf + b + Kp·e ，  ḃ = e / Ti
  *
  *           稳态：只要 e ≠ 0 积分就在动，b 一直修到 n̂ = n_enc 为止，
  *           所以融合值与编码器之间**没有稳态误差**（只剩编码器自身的量化）。
  */
void SpeedRPM_Update(int16_t EncL, int16_t EncR)
{
	int32_t EncQ4L = ((int32_t)EncL * SL_ENC_TO_RPM_Q12) >> (SL_Q - 4);	//编码器转速，Q4
	int32_t EncQ4R = ((int32_t)EncR * SL_ENC_TO_RPM_Q12) >> (SL_Q - 4);
	int32_t FuseL  = SpdFiltL + SpdBiasL;		//Q4，EMF平滑值 + 慢偏置
	int32_t FuseR  = SpdFiltR + SpdBiasR;
	int32_t ErrL, ErrR, ActL, ActR;

	/*编码器测速单独存一份：融合的绝对基准，示波要单独看这一路*/
	EncSpdL = (int16_t)((EncQ4L + 8) >> 4);	//+8 同样是四舍五入
	EncSpdR = (int16_t)((EncQ4R + 8) >> 4);

	/*本拍误差：编码器（绝对基准）− 融合值，Q4（1LSB=1/16rpm）*/
	ErrL = EncQ4L - FuseL;
	ErrR = EncQ4R - FuseR;

	/*比例项：本拍直接抵掉误差的 1/8，只体现在输出上，不进状态；
	  这样 P 不会像积分那样"攒"成永久偏移，误差归零时它就自己消失。
	  末尾 +8 是 Q4 转 rpm 的四舍五入：直接 >>4 对正数永远向下取整，
	  会让输出系统性偏低 0.5rpm，那本身就是个稳态误差*/
	ActL = (FuseL + ErrL / (int32_t)(1 << SL_FUSE_KP_SHIFT) + 8) >> 4;	//+8：Q4转rpm四舍五入
	ActR = (FuseR + ErrR / (int32_t)(1 << SL_FUSE_KP_SHIFT) + 8) >> 4;

	/*静止死区：只有编码器这一拍确实没走（0 个计数）才归零，此时编码器本来就该读 0，
	  不构成误差；行进中哪怕只有 1 个计数（2.94rpm）也不归零，照实报*/
	if (EncQ4L == 0 && ActL > -SL_FUSE_DB && ActL < SL_FUSE_DB)	{ActL = 0;}
	if (EncQ4R == 0 && ActR > -SL_FUSE_DB && ActR < SL_FUSE_DB)	{ActR = 0;}

	SpdActL = (int16_t)ActL;
	SpdActR = (int16_t)ActR;

	/*积分项：带余数的 b += e/32。直接写 b += Err/32 时 |e|<2rpm 会被整除成 0，
	  积分器提前停住，残留最多 2rpm 的假稳态误差；这里把余数留到下一拍继续用，
	  等效于精确的小数积分，收敛分辨率 1/16rpm。
	  用 >> 而不是 /：算术右移对负值向 -inf 取整，配合 &31 取余，正负对称*/
	SpdRemL += ErrL;
	SpdRemR += ErrR;
	SpdBiasL += SpdRemL >> SL_FUSE_TI_SHIFT;
	SpdBiasR += SpdRemR >> SL_FUSE_TI_SHIFT;
	SpdRemL &= (int32_t)((1 << SL_FUSE_TI_SHIFT) - 1);
	SpdRemR &= (int32_t)((1 << SL_FUSE_TI_SHIFT) - 1);

	/*偏置限幅：EMF 标定偏得再多也不让融合值被拖走，同时防编码器掉线时积分跑飞*/
	if (SpdBiasL >  (SL_FUSE_BIAS_MAX << 4))	{SpdBiasL =  (SL_FUSE_BIAS_MAX << 4);}
	if (SpdBiasL < -(SL_FUSE_BIAS_MAX << 4))	{SpdBiasL = -(SL_FUSE_BIAS_MAX << 4);}
	if (SpdBiasR >  (SL_FUSE_BIAS_MAX << 4))	{SpdBiasR =  (SL_FUSE_BIAS_MAX << 4);}
	if (SpdBiasR < -(SL_FUSE_BIAS_MAX << 4))	{SpdBiasR = -(SL_FUSE_BIAS_MAX << 4);}
}

/**
  * 函    数：速度环节拍，每50ms一次
  * 参    数：EncL / EncR 编码器这段时间的增量（计数）
  * 返 回 值：无
  * 说    明：先互补融合得到实际转速，再按转速误差做PI；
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
  * 函    数：反电动势转速平滑，每1ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：一阶低通（τ=8ms），直接在1ms的反电动势估算值上平滑，
  *           压掉开关纹波和电流环 PI 抖动，作为互补融合的快通道
  */
void SpeedLoop_FilterTick(void)
{
	SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)EmfSpdR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}
