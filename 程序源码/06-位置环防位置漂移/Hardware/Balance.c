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
      1ms ：SpdCmdRaw --低通--> θref（±15°）
      1ms ：θref - θ --P---> ωref（陀螺LSB，±BAL_RATE_MAX）
      1ms ：ωref - ω --PI--> CurRef（mA，±1200）
      20kHz：电流环跟踪 CurRef，当它是理想电流源

      50ms：TurnRef - (SpdActL - SpdActR) --PI--> ΔI（±BAL_TURN_CUR_MAX）
      1ms ：CurRefL = CurRef + ΔI，CurRefR = CurRef - ΔI，合成后钳到 ±CL_REF_MAX
            转向环与直立环并联：只改两轮电流的"差"，不改"和"（总推力）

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

  五、安全
      · 使能瞬间清积分、清指令，避免上一页残留推动电机
      · |θ| > 40° 自动停机（BalFall=1），防止倒地后电机拖着车跑
      · 停机走短路制动：关电流环只是不写 CCR，硬件仍保持上次值
  ========================================================================*/

/*增益不在这里：四个 MyPID_t 由 main 持有并填好数值，本文件只按形参用*/

/*BalThetaRef / BalTheta / BalCurCmd / BalTurnRef / BalTurnCmd 的定义已移到 User/main.c*/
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
	BalCurCmd = 0;   //目标电流
	BalTurnRef = 0;  //目标差速
	BalTurnCmd = 0;  //差动电流
}

/**
  * 函    数：直立环使能/停止
  * 参    数：En 1=闭环，0=停机（短路制动）
  * 参    数：PidSpd 速度环 PI 状态，0->1 时清积分
  * 参    数：PidTurn 转向环 PI 状态，0->1 时清积分
  * 返 回 值：无
  * 说    明：0->1 时清积分与指令，否则上次残留的积分会在使能瞬间推一个电流出去；
  *           1->0 时显式清 CCR，因为关电流环只是停止写，硬件会保持上一次的占空比
  */
void Balance_SetEnable(uint8_t En, MyPID_t *PidSpd, MyPID_t *PidTurn)
{
	if (En)
	{
		if (!BalEn)
		{
			MyPID_Reset(PidSpd);			//速度环积分清零，避免上一页残留推着车走
			MyPID_Reset(PidTurn);			//转向环积分清零，否则一使能就自己拐一下
			BalThetaRef = 0;
			BalRateRef = 0;
			BalCurCmd = 0;
			BalTurnCmd = 0;
			BalFall = 0;
			BalEn = 1;
		}
	}
	else
	{
		BalEn = 0;
		BalCurCmd = 0;
		BalTurnCmd = 0;						//差动电流也要清，否则停车后仍挂着上一拍的差速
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

/**
  * 函    数：角速度环 PID，1ms 一拍
  * 参    数：RateRef 目标角速度，陀螺LSB（角度环输出）
  * 参    数：RateAct 实测角速度，陀螺LSB（Att_GyroRaw，即 OLED 的 GX）
  * 参    数：Pid     PID 参数，调用方持有（main 里 MyPID_Init 填好）
  * 返 回 值：电流指令，mA，已限幅 ±BAL_CUR_MAX
  * 说    明：本环对象是负增益（电流>0 → 车轮前推 → 车体后仰 → GX 变小），
  *           所以误差取 (实测-目标) 才是负反馈。
  *           实现上把 Ref/Act 对调后交给 MyPID_Compute：它的 E = Ref-Act
  *           正好等于 (RateAct-RateRef)，积分、限幅、抗饱和全部复用。
  *           对调之后它的 D 项变成对"目标"微分，而目标是角度环输出、不是要阻尼的
  *           实测角速度，所以调用前把 KdQ 临时置 0 屏蔽掉，改由本函数对 RateAct
  *           自己做一拍差分，符号取正：GX 增大（车往前倒得更快）→ 给正电流
  *           → 车轮前推 → GX 变小，与 P/I 两项的负反馈方向一致。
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
  * 函    数：转向环 PI，50ms 一拍
  * 参    数：DifRef 目标差速，rpm（右摇杆，左-右为正）
  * 参    数：DifAct 实测差速，rpm（SpdActL - SpdActR）
  * 参    数：Pid    差动电流 PI 状态，调用方持有
  * 返 回 值：差动电流 ΔI，mA，已按 Pid->OutMaxQ 限幅
  * 说    明：参考工程把 TurnPID.Out 当"差分PWM"，PWML=Ave+Dif、PWMR=Ave-Dif；
  *           这里换成差分电流，ΔI 同样加左轮、减右轮，由电流环去跟踪。
  *           对象是正增益（ΔI 为正 → 左轮电流大 → 左轮快 → 差速变大），
  *           所以误差按常规取 (目标-实测)，直接用 MyPID_Compute，不像角速度环
  *           那样要把 Ref/Act 对调。
  *           实测差速来自 50ms 一次的编码器，1 计数≈2.94rpm，本身是阶梯量；
  *           若低增益下出现持续抖动，先把 tkp 降下来，别急着加微分（本环无 D）。
  */
int16_t TurnLoop_Update(int16_t DifRef, int16_t DifAct, MyPID_t *Pid)
{
	return (int16_t)MyPID_Compute(Pid, DifRef, DifAct);
}

/**
  * 函    数：串口/蓝牙在线改增益
  * 参    数：Name      "akp"/"akd"/"rkp"/"rki"/"rkd"/"tkp"/"tki"/"vkp"/"vki"
  *                      /"poskp"/"poskd"
  * 参    数：ValQ1000 物理值×1000（与 OLED 显示的数是同一个）
  * 参    数：PidAng    角度环参数，akp/akd 落在 KpQ/KdQ
  * 参    数：PidRate   角速度环参数，rkp/rki/rkd 落在 KpQ/KiQ/KdQ
  * 参    数：PidTurn   转向环参数，tkp/tki 落在 KpQ/KiQ
  * 参    数：PidSpd    速度环参数，vkp/vki 落在 KpQ/KiQ
  * 参    数：PidPos    位置环参数，poskp/poskd 落在 KpQ/KdQ
  * 返 回 值：1=已生效，0=名称不认识
  * 说    明：结构体存的是 Q12，上位机发的是 Q1000，所以先算一次 q = Q1000×4096/1000；
  *           后面每个名字只是把同一个 q 装进自己那一个字段，不碰其他字段，
  *           所以调 rkp 不会把 KdQ 清掉。先做范围钳位，防止手误发 1e9 导致乘法溢出。
  */
uint8_t Balance_SetGain(const char *Name, int32_t ValQ1000,
                        MyPID_t *PidAng, MyPID_t *PidRate,
                        MyPID_t *PidTurn, MyPID_t *PidSpd, MyPID_t *PidPos)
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
	else if (strcmp(Name, "tkp") == 0)
	{
		PidTurn->KpQ = q;
	}
	else if (strcmp(Name, "tki") == 0)
	{
		PidTurn->KiQ = q;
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
