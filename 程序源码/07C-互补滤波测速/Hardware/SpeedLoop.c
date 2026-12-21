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

  五、测速互补滤波（本工程相对 07B 的全部差别）
      两种测速的误差性质是互补的：
        · 反电动势：1ms 就有新值，延迟小；但 Ra、Ce 的标定误差、MOS 压降、
          温漂都以“慢偏置”的形式进结果，稳态读数会整体偏几十 rpm 且随时间漂。
        · 编码器：50ms 窗口计数，等效延迟约半窗 25ms；但没有偏置，长时间跑
          不会漂，缺点只是分辨粗（2.94rpm/计数）。
      于是把 EMF 当“快通道”、编码器当“慢基准”，用一条慢速 PI 把两者对齐：

          e  = n_enc − n̂ ,      n̂ = n_emf + b + Kp·e ,      ḃ = e / Ti

      · P 项（Kp=1/8）：只用本拍误差直接抵掉一部分，只进输出、不进状态。
        作用是压住起步、突变、Ra 偏置跳变时的瞬时偏差，不用等积分慢慢磨；
        误差归零时它自己消失，不会攒成永久偏移。
      · I 项（Ti=1.6s，50ms 的 32 拍）：唯一能真正把稳态误差磨到 0 的环节。
        取 Kp=0 时传递函数就是标准互补滤波：

            n̂ = τs/(1+τs) · n_emf  +  1/(1+τs) · n_enc

        也就是 **EMF 高通 + 编码器低通**，τ 取 1.6s，交越约 0.1Hz。

      τ 取 1.6s 的理由：交越频率远低于速度环 0.5Hz 的交越点，编码器那 25ms
      窗口延迟几乎不进环路相位；同时足够快，能跟踪温漂和 Ce/Ra 标定偏差
      这类分钟级的慢变。

      为什么不用“固定权重 α”的写法（俯仰角那种 α·acc + (1−α)·gyro）：
        固定权重时稳态残差就是 α×(EMF 偏置)，α 小则收敛慢、α 大则残差大，
        只能在两者之间折中。这里的 α 由积分器自动决定——只要 e≠0 就一直在动，
        所以 **融合值与编码器的稳态误差严格为 0**，残差只剩编码器自身的量化
        （一个计数 2.94rpm，均摊到 ±1.47rpm）。

      两处容易踩的细节：
        · 积分器带余数（SpdRemL/R）：直接写 b += e/32 时，|e|<2rpm 会被整除成 0，
          积分器提前停住，残留最多 2rpm 的“假”稳态误差；把余数留着下一拍继续用，
          等效于精确的小数积分，收敛分辨率降到 1/16 rpm。
        · 静止死区只对“编码器本拍 0 个计数”生效：此时编码器本来就该读 0，
          把 ±3rpm 归零不构成误差；行进中哪怕只有 1 个计数（2.94rpm）也照实报。
          若死区改成无条件生效，低速段就会出现“融合值 0 / 编码器 2.9”的稳态差。
      修不了的部分：由电流引起的瞬时误差（δRa·I/Ce，1A 约 20rpm），
      它跟着电流指令变，不在偏置跟踪的带宽内，只能靠标定 Ra 减小。
  ========================================================================*/
#define SL_Q			12						//速度环系数的定点小数位数
#define SL_KP_Q12		5000					//速度环Kp，Q12，单位mA/rpm
#define SL_KI_Q12		600						//速度环Ki*Ts，Q12，单位mA/rpm每拍
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

#define SL_FILT_SHIFT	3						//反电动势估算的平滑系数，1/8，即τ=8ms
#define SL_FUSE_KP_SHIFT	3					//融合P系数 1/8（Kp=0.125），只压瞬态，不进状态
#define SL_FUSE_TI_SHIFT	5					//融合I的时间常数 2^5×50ms=1.6s，每拍修正误差的1/32
#define SL_FUSE_DB		3						//静止死区，rpm：仅当编码器本拍0计数时把±3rpm归零
#define SL_FUSE_BIAS_MAX	150					//偏置限幅，rpm，EMF标定偏太多也不让融合值被拖走


volatile int16_t SpdActL, SpdActR;			//实测转速，输出轴rpm（1LSB=1rpm），50ms刷新
volatile int16_t SpdRefL, SpdRefR;
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的转速，Q4（1/16 rpm），给反电动势前馈
volatile uint8_t SpdLoopEn;					//1=速度环运行，输出写电流环目标；0=不干预

static MyPID_t PidSpdL, PidSpdR;			//两轮各一份速度PI状态
static int32_t SpdBiasL, SpdBiasR;			//Q4，EMF 相对编码器的慢偏置 b，互补滤波的积分状态
static int32_t SpdRemL, SpdRemR;			//Q4，积分器的余数（0~31），保证 |e| 很小时也继续磨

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
	SpdBiasL = 0;
	SpdBiasR = 0;
	SpdRemL = 0;
	SpdRemR = 0;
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
			/*把 EMF 平滑值锚到当前实测值、偏置清零，融合值就接着上一拍走，
			  不会因为残留的偏置在使能瞬间跳一下*/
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
  * 函    数：测速互补融合节拍，每50ms一次
  * 参    数：EncL / EncR 编码器这50ms的增量（计数）
  * 返 回 值：无
  * 说    明：EMF 走快通道（1ms 估算 + 8ms 低通，实时但会慢漂），
  *           编码器做绝对基准（50ms 窗口，粗但不漂）。见文件头第五节。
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
