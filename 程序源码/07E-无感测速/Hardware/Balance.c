#include "stm32f10x.h"                  // Device header
#include <string.h>
#include "MyPID.h"
#include "Attitude.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "Motor.h"
#include "Balance.h"

/*============== 四环串级：速度环 PI → 角度环 P → 角速度环 PI ===============
  一、数据流
      50ms：SpdRef - SpdAct --PI--> SpdCmdRaw（角度LSB）
      1ms ：SpdCmdRaw --低通--> θref（±10°）
      1ms ：θref - θ --P---> ωref（陀螺LSB，±BAL_RATE_MAX）
      1ms ：ωref - ω --PI--> CurRef（mA，±1200）
      1ms ：CurRef --滞后(3Hz,−45°)--> --超前(0.5Hz,+45°)--> CurRef'（±1200）
      20kHz：电流环跟踪 CurRef'，当它是理想电流源

      1ms ：YawRef - YawAct --PI--> ΔI（±BAL_YAW_CUR_MAX）
      1ms ：CurRefL = CurRef + ΔI，CurRefR = CurRef - ΔI，合成后钳到 ±CL_REF_MAX
            转向环与直立环并联：只改两轮电流的"差"，不改"和"（总推力）

  一之二、转向环为什么改成陀螺
      07C 拿 50ms 的编码器差速做反馈：2.94rpm/计数、半窗延迟 25ms，
      轮子一打滑，差速就与实际转向脱节。GZ 直接测车体绕竖直轴的角速度，
      2kHz 采样、1ms 进环、分辨率 0.00875°/s，这才是转向环真正要控的量。
      换成角速度后转向环从 50ms 提到 1ms，带宽不再被编码器窗口限制。

  二、为什么速度环输出是"角度"而不是"电流"
      平衡车的行进靠"往哪边倒"实现：想往前走就先把重心前倾，车为了不倒
      自然往前加速。所以速度环的输出天然是倾角指令，角度环才是给角速度的。
      这也解释了速度环对象里那个 1/s：V/Θ = (g/s)(1-s²/ωz²)，
      角度是加速度的积分，稳态下倾角多大，加速度就多大。

  三、角度环 D 项用陀螺
      角度 1 LSB = 0.0055°，Kd 折算下来单 LSB 就是几十 mA 的假微分；
      陀螺 1 LSB = 8.75mdps，折算只有 0.01mA 级，差三个数量级。
      陀螺本身又是"实测值的微分"，天然满足微分先行，参考值跳变不进 D 项。
      插了角速度环之后这一项通常留 0，只作为临时加重阻尼的手段。

  四、角速度环的误差为什么要反着取
      本环对象是负增益：电流为正 → 车轮前推 → 车体后仰 → GX 变小。
      若按常规取 (目标-实测)，误差一正就成了正反馈。取 (实测-目标) 之后，
      目标为 0 而 GX 为负时误差为正，输出正电流把车轮往前送、把 GX 拉回 0，
      这正是"要用负角速度纠正前倾"的那一步。

  五、校正级为什么串在角速度环输出之后
      角速度环是整条串级里最后一个"有相位滞后"的环节：PI 的积分在低频贡献 −90°，
      陀螺的一拍差分和 1ms 任务又各添一点延迟。超前级把这段相位提前买回来
      （0.5Hz +45°），代价是 1Hz 以上增益被抬高；滞后级再把中高频压回去
      （3Hz −45°，13Hz 以上到 1/α），两级串联后直流与高频增益都是 1。
      串在这一级而不是角度环之后，是因为它只该改内侧电流回路的相位：
      放到外面会把速度环、位置环一起卷进来，那两环的低频刚度就不再是 1:1。

  六、安全
      · 使能瞬间清积分、清指令，避免上一页残留推动电机
      · |θ| > 40° 自动停机（BalFall=1），防止倒地后电机拖着车跑
      · 停机走短路制动：关电流环只是不写 CCR，硬件仍保持上次值
  ========================================================================*/

/*增益不在这里：四个 MyPID_t 由 main 持有并填好数值，本文件只按形参用*/

/*BalThetaRef / BalTheta / BalCurCmd / BalYawRef / BalYawAct / BalYawCmd
  的定义已移到 User/main.c*/
volatile uint8_t BalEn;						//1=直立环运行
volatile uint8_t BalFall;					//1=曾因倾角过大自动停机

/**
  * 函    数：直立环初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：必须在 SpeedLoop_Init 之后（借它的测速变量），
  *           必须在 Timer_Init 之前（中断里会用到这些状态）
  */
void Balance_Init(void)
{
	//平衡车运行状态量
	BalEn = 0;
	BalFall = 0;
	BalThetaRef = 0; //目标角度
	BalRateRef = 0;  //目标角速度
	BalTheta = 0;    //实际角度
	BalCurCmd = 0;   //共模电流指令
	BalYawRef = 0;   //目标偏航角速度，0.1°/s
	BalYawAct = 0;   //实测偏航角速度，0.1°/s
	BalYawCmd = 0;   //差动电流
}

/**
  * 函    数：直立环使能/停止
  * 参    数：En 1=闭环，0=停机（短路制动）
  * 参    数：PidSpd 速度环 PI 状态，0->1 时清积分
  * 参    数：PidYaw 转向（偏航）环 PI 状态，0->1 时清积分
  * 返 回 值：无
  * 说    明：0->1 时清积分与指令，否则上次残留的积分会在使能瞬间推一个电流出去；
  *           1->0 时显式清 CCR，因为关电流环只是停止写，硬件会保持上一次的占空比
  */
void Balance_SetEnable(uint8_t En, MyPID_t *PidSpd, MyPID_t *PidYaw)
{
	if (En)
	{
		if (!BalEn)
		{
			MyPID_Reset(PidSpd);			//速度环积分清零，避免上一页残留推着车走
			MyPID_Reset(PidYaw);			//转向环积分清零，否则一使能就自己拐一下
			BalThetaRef = 0;
			BalRateRef = 0;
			BalCurCmd = 0;
			BalYawCmd = 0;
			BalFall = 0;
			BalEn = 1;
		}
	}
	else
	{
		BalEn = 0;
		BalCurCmd = 0;
		BalYawCmd = 0;						//差动电流也要清，否则停车后仍挂着上一拍的转向
		CurRefL = 0;
		CurRefR = 0;
		Motor_SetDuty(1, 0);
		Motor_SetDuty(2, 0);
	}
}

/**
  * 函    数：角度环 PD，1ms 一拍
  * 参    数：ThetaRef 目标俯仰角，角度LSB（已低通、已限幅）
  * 参    数：ThetaAct 实测俯仰角，角度LSB（前倾为正）
  * 参    数：Pid      PD 参数，调用方持有（main 里 MyPID_Init 填好）
  * 返 回 值：目标角速度，陀螺LSB，已限幅 ±BAL_RATE_MAX
  * 说    明：ωref = Kp·(θref-θ) - Kd·(θ-θ_last)
  *           前倾过头（θ>θref）时输出负的目标角速度，即"往回转"；
  *           角速度环再把这个负目标变成正电流（见 RateLoop_Update）。
  *           D 项对实测角差分、符号取负：θ 增大时压低 ωref，与 P 项同向抑制。
  *           内层角速度环本身已是一个高带宽的微分环节，两级微分串联后
  *           相位容易被推过头，Kd 必须从小给。
  *           只借 KpQ/KdQ/QBits/LastAct/FirstRun，不能改调 MyPID_Compute。
  */
int16_t AngleLoop_Update(int16_t ThetaRef, int16_t ThetaAct, MyPID_t *Pid)
{
	int32_t u;
	int32_t D = 0;

	u  = Pid->KpQ * ((int32_t)ThetaRef - (int32_t)ThetaAct);

	if (Pid->FirstRun)
	{
		Pid->FirstRun = 0;
	}
	else
	{
		D = ((int32_t)ThetaAct - Pid->LastAct) * Pid->KdQ;
	}
	Pid->LastAct = ThetaAct;

	u -= D;
	u >>= Pid->QBits; //QBits表示二进制数的小数点往右移动(Bits)位

	if (u >  BAL_RATE_MAX)	{u =  BAL_RATE_MAX;}
	if (u < -BAL_RATE_MAX)	{u = -BAL_RATE_MAX;}

	return (int16_t)u;
}

/*---------- 角速度环输出的一阶超前校正 ----------
  C(s) = (1+sTz)/(1+sTp) = g∞ + (1-g∞)/(1+sTp)
  零点 1.3013 rad/s（0.207Hz）、极点 7.5845 rad/s（1.207Hz），α=Tz/Tp=5.828，
  在 f=0.5Hz 处给出 45° 超前、√α=2.41 倍增益；直流增益为 1，低频刚度不变，
  高频顶到 5.83 倍（陀螺噪声、振动一并进来，由后面的滞后级压回去）。
  内部一阶低通用 Tustin 离散（Ts=1ms）：
      y[k] = y[k-1] + [A(x[k]+x[k-1]) - (1-B)y[k-1]] >> 12
  A = 1/(1+2Tp/Ts) = 0.003663、B = 0.992676 取 Q12；g∞、1-g∞ 也取 Q12。
  30 = 2×15、23873-19777 = 4096，所以低通稳态与直流增益在整数域精确成立，
  不会因为右移截断留下死区。
  校正放在 PID 限幅之前：PidRate 的 OutMaxQ 仍是 ±BAL_CUR_MAX，积分不被放大。
  ------------------------------------------------------------------*/
#define LEAD_A_Q12		15			//一阶低通系数 A，Q12
#define LEAD_OMB_Q12	30			//1-B，Q12（=A×2，低通稳态精确为 x）
#define LEAD_GHF_Q12	23873		//高频增益 g∞=Tz/Tp=5.828，Q12
#define LEAD_GDL_Q12	(-19777)	//1-g∞=-4.828，Q12

static int32_t LeadY;				//一阶低通状态，Q12
static int32_t LeadLastX;			//上一拍输入

/**
  * 函    数：超前校正，1ms 一拍
  * 参    数：x     角速度环 PID 输出（含本环自算的 D 项），mA
  * 参    数：Reset 1=清状态（使能或复位后的首拍）
  * 返 回 值：校正后的电流指令，mA，未限幅
  * 说    明：状态只有一个，跟着 PidRate 的 FirstRun 清零，避免上一页残留
  *           在使能瞬间被超前放大成一下冲击。
  */
static int32_t Lead_Update(int32_t x, uint8_t Reset)
{
	int32_t u;

	if (Reset)	{LeadY = 0; LeadLastX = 0;}

	LeadY += (LEAD_A_Q12 * (x + LeadLastX)) - ((LEAD_OMB_Q12 * LeadY) >> 12);
	LeadLastX = x;
	u = (LEAD_GHF_Q12 * x + LEAD_GDL_Q12 * (LeadY >> 12)) >> 12;

	return u;
}

/*---------- 角速度环输出的一阶滞后校正 ----------
  C(s) = (1+sT1)/(1+sT2)，T1=21.975ms、T2=128.078ms，α=T2/T1=5.828，
  与超前级用同一个 α，只是零极点反过来：极点在前、零点在后。
  极点 1.243Hz、零点 7.243Hz，最大滞后点落在 3Hz：3Hz 处 −45°、0.414 倍，
  高频平台 1/α=0.1716（−15.3dB）。
  与超前级串联后：直流增益仍为 1，0.5Hz 净 +27°、3Hz 净 −27°，
  10Hz 只剩 1.22 倍、13Hz 1.14 倍，超前级在高频顶到 5.83 倍的噪声放大被彻底抵消。
  离散照抄超前级那套：Tustin + 单状态式 g∞'+(1-g∞')/(1+sT2)，g∞'=1/α。
  32 = 2×16、703+3393 = 4096，直流增益与低通稳态在整数域精确成立。
  ------------------------------------------------------------------*/
#define LAG_A_Q12		16			//一阶低通系数 A=1/(1+2T2/Ts)，Q12
#define LAG_OMB_Q12		32			//1-B，Q12（=A×2，低通稳态精确为 x）
#define LAG_GLF_Q12		703			//高频增益 1/α=0.1716，Q12
#define LAG_GDL_Q12		3393		//1-1/α=0.8284，Q12

static int32_t LagY;				//一阶低通状态，Q12
static int32_t LagLastX;			//上一拍输入

/**
  * 函    数：滞后校正，1ms 一拍
  * 参    数：x     角速度环 PID 输出（含本环自算的 D 项），mA
  * 参    数：Reset 1=清状态（使能或复位后的首拍）
  * 返 回 值：校正后的电流指令，mA，未限幅
  * 说    明：输入由 PidRate 的 OutMaxQ 限在 ±1200，32×4096×1200=1.6e8，
  *           离 int32 上限还有一个数量级以上，D 项怎么调都撑不爆它。
  */
static int32_t Lag_Update(int32_t x, uint8_t Reset)
{
	int32_t u;

	if (Reset)	{LagY = 0; LagLastX = 0;}

	LagY += (LAG_A_Q12 * (x + LagLastX)) - ((LAG_OMB_Q12 * LagY) >> 12);
	LagLastX = x;
	u = (LAG_GLF_Q12 * x + LAG_GDL_Q12 * (LagY >> 12)) >> 12;

	return u;
}

/**
  * 函    数：角速度环 PID，1ms 一拍
  * 参    数：RateRef 目标角速度，陀螺LSB（角度环输出）
  * 参    数：RateAct 实测角速度，陀螺LSB（Att_GyroRaw，即 OLED 的 GX）
  * 参    数：Pid     PID 参数，调用方持有（main 里 MyPID_Init 填好）
  * 返 回 值：电流指令，mA，经超前+滞后两级校正后限幅 ±BAL_CUR_MAX
  * 说    明：本环对象是负增益（电流>0 → 车轮前推 → 车体后仰 → GX 变小），
  *           所以误差取 (实测-目标) 才是负反馈。
  *           实现上把 Ref/Act 对调后交给 MyPID_Compute：它的 E = Ref-Act
  *           正好等于 (RateAct-RateRef)，积分、限幅、抗饱和全部复用。
  *           对调之后它的 D 项变成对"目标"微分，而目标是角度环输出、不是要阻尼的
  *           实测角速度，所以调用前把 KdQ 临时置 0 屏蔽掉，改由本函数对 RateAct
  *           自己做一拍差分，符号取正：GX 增大（车往前倒得更快）→ 给正电流
  *           → 车轮前推 → GX 变小，与 P/I 两项的负反馈方向一致。
  *           最后整体过滞后+超前两级校正（3Hz 处 −45°、0.5Hz 处 +45°），
  *           再限幅返回。
  */
int16_t RateLoop_Update(int16_t RateRef, int16_t RateAct, MyPID_t *Pid)
{
	static int32_t LastAct;				//上一拍的实测角速度，本环只有这一个实例
	static uint8_t Started;				//上电首拍还没有历史值可比，不出微分
	uint8_t First = Pid->FirstRun;		//必须在 MyPID_Compute 之前读，它会把标志清掉
	int32_t KdQ = Pid->KdQ;
	int32_t u;

	Pid->KdQ = 0;						//对调后 D 会打在目标上，先屏蔽，改由下面自己对实测求差分
	u = MyPID_Compute(Pid, RateAct, RateRef);
	Pid->KdQ = KdQ;

	if (First || !Started)	{Started = 1;}
	else					{u += (((int32_t)RateAct - LastAct) * KdQ) >> Pid->QBits;}
	LastAct = RateAct;

	u = Lag_Update(u, First);			//一阶滞后：3Hz 处 -45°，高频压到 1/α
	u = Lead_Update(u, First);			//一阶超前：0.5Hz 处 +45°、2.41 倍

	if (u >  BAL_CUR_MAX)	{u =  BAL_CUR_MAX;}
	if (u < -BAL_CUR_MAX)	{u = -BAL_CUR_MAX;}

	return (int16_t)u;
}

/**
  * 函    数：倾角指令低通，1ms 一拍
  * 参    数：RawRef  速度环给出的原始指令，角度LSB，50ms 才更新一次
  * 参    数：Q4State 低通累加器，Q4（1/16 LSB），调用方持有，首拍传 0
  * 返 回 值：平滑后的倾角指令，角度LSB
  * 说    明：一阶低通 τ = 1ms×2^4 = 16ms，与整定时的 16ms 对应。
  *           用 Q4 定点累加，避免差值小于 16 时右移被截成 0（会留死区）。
  *           必须在 1ms 里跑：若放到 50ms 分支按 1ms 步长累加，
  *           等效时间常数被放大 50 倍（仿真里踩过，超调 11%→84%）。
  */
int16_t PitchRef_Filter(int16_t RawRef, int32_t *Q4State)
{
	*Q4State += (((int32_t)RawRef << 4) - *Q4State) >> BAL_LP_SHIFT;

	return (int16_t)(*Q4State >> 4);
}

/**
  * 函    数：速度环 PI，50ms 一拍
  * 参    数：SpdRef 目标转速，rpm（两轮已取平均）
  * 参    数：SpdAct 实测转速，rpm（两轮已取平均）
  * 参    数：Pid    PI 状态，调用方持有
  * 返 回 值：倾角指令，角度LSB
  * 说    明：输出是"角度"不是"电流"——想往前走就先把重心前倾，
  *           车为了不倒自然加速。这一级是整条串级的外环。
  */
int16_t SpeedLoop_PitchUpdate(int16_t SpdRef, int16_t SpdAct, MyPID_t *Pid)
{
	return (int16_t)MyPID_Compute(Pid, SpdRef, SpdAct);
}

/**
  * 函    数：位置环 PD，50ms 一拍
  * 参    数：PosErr_mm 位置误差，mm（目标位移 - 实际位移，正=落后）
  * 参    数：Pid       PD 状态，调用方持有
  * 返 回 值：倾角指令，角度LSB，已按 Pid->OutMaxQ 限幅
  * 说    明：误差为正（落后于目标）时给出正倾角指令，车往前追，符号与速度环一致。
  *           D 对误差本身差分，等价于老项目把 -E 塞进 Actual 通道：
  *           那里 D=Kd×(PrevActual-Actual)=Kd×(E-Eprev)，此处直接写差分，结果相同。
  *           首拍只记误差不出 D，避免启动瞬间从 0 跳到当前误差算出一个假微分。
  */
int16_t PositionLoop_Update(int32_t PosErr_mm, MyPID_t *Pid)
{
	int32_t u;

	u = (Pid->KpQ * PosErr_mm) >> Pid->QBits;

	if (Pid->FirstRun)
	{
		Pid->FirstRun = 0;
	}
	else
	{
		u += ((PosErr_mm - Pid->LastAct) * Pid->KdQ) >> Pid->QBits;
	}
	Pid->LastAct = PosErr_mm;

	if (u >  Pid->OutMaxQ)	{u =  Pid->OutMaxQ;}
	if (u < -Pid->OutMaxQ)	{u = -Pid->OutMaxQ;}

	return (int16_t)u;
}

/**
  * 函    数：偏航角速度换算，1ms 一拍
  * 参    数：GyroZ 偏航轴角速度，陀螺LSB（Att_YawRaw，已减零偏）
  * 返 回 值：偏航角速度，0.1°/s，右转为正
  * 说    明：① 先乘 BAL_YAW_SIGN 把"右转为负"的原始 GZ 翻成"右转为正"；
  *           ② 1 陀螺LSB = 8.75mdps = 0.0875 个 0.1°/s = 7/80，
  *              用整数乘 7 除 80，并按符号补半个单位做四舍五入；
  *           ③ 输入 ±32767 → 输出约 ±2867（±286.7°/s），int16 装得下。
  *           全量程误差 ≤ 0.05°/s，见 _verify_yaw.py 的穷举核对。
  */
int16_t YawRate_FromGyro(int16_t GyroZ)
{
	int32_t g = (int32_t)BAL_YAW_SIGN * (int32_t)GyroZ;

	if (g >= 0)	{return (int16_t)((g * BAL_YAW_LSB_NUM + BAL_YAW_LSB_DEN / 2) / BAL_YAW_LSB_DEN);}
	else		{return (int16_t)((g * BAL_YAW_LSB_NUM - BAL_YAW_LSB_DEN / 2) / BAL_YAW_LSB_DEN);}
}

/**
  * 函    数：转向环（偏航角速度环）PI，1ms 一拍
  * 参    数：YawRef 目标偏航角速度，0.1°/s（右摇杆，右转为正）
  * 参    数：YawAct 实测偏航角速度，0.1°/s（来自 GZ）
  * 参    数：Pid    差动电流 PI 状态，调用方持有
  * 返 回 值：差动电流 ΔI，mA，已按 Pid->OutMaxQ 限幅
  * 说    明：ΔI 加左轮、减右轮：ΔI>0 → 左轮电流大 → 左轮快 → 车向右转
  *           → 偏航角速度（右转为正）变大。对象是正增益，
  *           所以误差按常规取 (目标-实测)，直接用 MyPID_Compute，
  *           不像直立角速度环那样要把 Ref/Act 对调。
  *           反馈量现在是 1ms 更新的陀螺，不再是 50ms 一档的编码器差速；
  *           若出现高频抖动，先把 tkp 降下来——本环没有 D，不要靠加微分压。
  */
int16_t YawLoop_Update(int16_t YawRef, int16_t YawAct, MyPID_t *Pid)
{
	return (int16_t)MyPID_Compute(Pid, YawRef, YawAct);
}

/**
  * 函    数：串口/蓝牙在线改增益
  * 参    数：Name      "akp"/"akd"/"rkp"/"rki"/"rkd"/"tkp"/"tki"/"vkp"/"vki"
  *                      /"tkp"/"tki"/"ykp"/"yki"/"vkp"/"vki"/"poskp"/"poskd"
  * 参    数：ValQ1000 物理值×1000（与 OLED 显示的数是同一个）
  * 参    数：PidAng    角度环参数，akp/akd 落在 KpQ/KdQ
  * 参    数：PidRate   角速度环参数，rkp/rki/rkd 落在 KpQ/KiQ/KdQ
  * 参    数：PidYaw    转向环参数，tkp/ykp 落 KpQ、tki/yki 落 KiQ
  * 参    数：PidSpd    速度环参数，vkp/vki 落在 KpQ/KiQ
  * 参    数：PidPos    位置环参数，poskp/poskd 落在 KpQ/KdQ
  * 返 回 值：1=已生效，0=名称不认识
  * 说    明：结构体存的是 Q12，上位机发的是 Q1000，所以先算一次 q = Q1000×4096/1000；
  *           后面每个名字只是把同一个 q 装进自己那一个字段，不碰其他字段，
  *           所以调 rkp 不会把 KdQ 清掉。先做范围钳位，防止手误发 1e9 导致乘法溢出。
  *           tkp/tki 保留 07C 的短名，同时接受语义更清楚的 ykp/yki。
  */
uint8_t Balance_SetGain(const char *Name, int32_t ValQ1000,
                        MyPID_t *PidAng, MyPID_t *PidRate,
                        MyPID_t *PidYaw, MyPID_t *PidSpd, MyPID_t *PidPos)
{
	int32_t q;

	if (ValQ1000 >  BAL_GAIN_Q1000_MAX)	{ValQ1000 =  BAL_GAIN_Q1000_MAX;}
	if (ValQ1000 < -BAL_GAIN_Q1000_MAX)	{ValQ1000 = -BAL_GAIN_Q1000_MAX;}
	q = ValQ1000 * 4096 / 1000;			//Q1000 换算成结构体用的 Q12，下面哪个名字就装进哪个字段

	if (strcmp(Name, "akp") == 0)
	{
		PidAng->KpQ = q;
	}
	else if (strcmp(Name, "akd") == 0)
	{
		PidAng->KdQ = q;
	}
	else if (strcmp(Name, "rkp") == 0)
	{
		PidRate->KpQ = q;
	}
	else if (strcmp(Name, "rki") == 0)
	{
		PidRate->KiQ = q;
	}
	else if (strcmp(Name, "rkd") == 0)
	{
		PidRate->KdQ = q;
	}
	else if (strcmp(Name, "tkp") == 0 || strcmp(Name, "ykp") == 0)
	{
		PidYaw->KpQ = q;
	}
	else if (strcmp(Name, "tki") == 0 || strcmp(Name, "yki") == 0)
	{
		PidYaw->KiQ = q;
	}
	else if (strcmp(Name, "vkp") == 0)
	{
		PidSpd->KpQ = q;
	}
	else if (strcmp(Name, "vki") == 0)
	{
		PidSpd->KiQ = q;
	}
	else if (strcmp(Name, "poskp") == 0)
	{
		PidPos->KpQ = q;
	}
	else if (strcmp(Name, "poskd") == 0)
	{
		PidPos->KdQ = q;
	}
	else
	{
		return 0;
	}
	return 1;
}
