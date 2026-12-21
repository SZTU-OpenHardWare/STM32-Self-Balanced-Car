#include "MyPID.h"

/**
  * 函    数：PID初始化
  * 参    数：KpQ / KiQ / KdQ 三个Q格式系数
  * 参    数：OutMax 输出限幅的工程单位
  * 参    数：QBits  小数位数
  * 返 回 值：无
  */
void MyPID_Init(MyPID_t *p, int32_t KpQ, int32_t KiQ, int32_t KdQ, int32_t OutMax, uint8_t QBits)
{
	p->KpQ = KpQ;
	p->KiQ = KiQ;
	p->KdQ = KdQ;
	p->QBits = QBits;
	p->OutMaxQ = OutMax << QBits;		//限幅值预先左移，省去每次运算的移位
	p->Integ = 0;
	p->Err = 0;
	p->LastAct = 0;
	p->FirstRun = 1;					//首拍只记录实测值，不出微分
}

/**
  * 函    数：清积分与历史实测值
  * 参    数：p 结构体指针
  * 返 回 值：无
  */
void MyPID_Reset(MyPID_t *p)
{
	p->Integ = 0;
	p->Err = 0;
	p->LastAct = 0;
	p->FirstRun = 1;
}

/**
  * 函    数：在线改增益
  * 参    数：p 结构体指针
  * 参    数：KpQ / KiQ / KdQ 新的 Q 格式系数
  * 返 回 值：无
  */
void MyPID_SetGain(MyPID_t *p, int32_t KpQ, int32_t KiQ, int32_t KdQ)
{
	p->KpQ = KpQ;
	p->KiQ = KiQ;
	p->KdQ = KdQ;
}

/**
  * 函    数：PID单步运算
  * 参    数：p 结构体指针
  * 参    数：Ref 目标值，Act 实际值
  * 返 回 值：输出量，工程单位
  * 说    明：纯定点；误差与三个系数相乘后都是Q格式，输出右移QBits还原
  *           微分项为 -Kd·ΔAct（微分先行），Ref 阶跃不产生微分尖峰；
  *           抗饱和用“条件积分”：输出已顶到限幅、误差还在往同一个方向推时，本拍不累积。
  *           只做积分限幅不够用——积分停在满量程后，误差反向时仍要从头退回来，
  *           退的过程输出一直饱和，速度环会冲过头（实测 0→1400rpm 终值冲到 1501rpm）
  */
int32_t MyPID_Compute(MyPID_t *p, int32_t Ref, int32_t Act)
{
	int32_t E = Ref - Act;						//本拍误差，工程单位
	int32_t P = E * p->KpQ;						//比例项，Q格式
	int32_t I = p->Integ + E * p->KiQ;			//试算的新积分，Q格式
	int32_t D = 0;								//微分项，Q格式
	int32_t U;

	/*微分先行：只对实测值微分，Ref 怎么跳都不产生微分尖峰。
	  E 里含着 Ref，若按 (E-LastErr) 微分，速度环每 50ms 更新一次倾角指令，
	  角度环每拍都会被打一记；只对 Act 微分则微分项始终连续。
	  复位后的第一拍没有历史实测值可比，跳过微分只记值。*/
	if (p->FirstRun)
	{
		p->FirstRun = 0;
	}
	else
	{
		D = -(Act - p->LastAct) * p->KdQ;
	}
	p->LastAct = Act;

	p->Err = E;

	U = P + I + D;										//试算输出，Q格式

	if (U > p->OutMaxQ)									//正向饱和
	{
		U = p->OutMaxQ;
		if (E > 0)	{I = p->Integ;}						//误差还在往同方向推，冻结积分
	}
	else if (U < -p->OutMaxQ)							//负向饱和
	{
		U = -p->OutMaxQ;
		if (E < 0)	{I = p->Integ;}
	}

	if (I > p->OutMaxQ)			{I = p->OutMaxQ;}		//积分自身也限幅
	else if (I < -p->OutMaxQ)	{I = -p->OutMaxQ;}
	p->Integ = I;

	return U >> p->QBits;								//Q格式还原成工程单位
}
