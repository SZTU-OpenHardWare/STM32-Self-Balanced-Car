#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "LSM6DS3.h"
#include "ADC.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"

/*OLED和LED测试*/
/*下载此段程序后，OLED屏幕上会显示一些测试内容，STM32板载的LED会以1s为周期闪烁*/
/*本次仅测试非阻塞按键与OLED显示，此段用#if 0屏蔽，保留备查*/
#if 0
int main(void)
{
	/*模块初始化*/
	OLED_Init();	//OLED初始化
	LED_Init();		//LED初始化，此LED为STM32板载连接在PC13端口的LED
	
	/*显示测试字符串*/
	/*此OLED模块与STM32入门教程中的OLED模块不一样，不能通用*/
	/*OLED模块教程，可以参考链接：https://www.bilibili.com/video/BV1EN41177Pc*/
	OLED_Printf(0, 0, OLED_8X16, "Hello World!");	//8X16字体
	OLED_Printf(0, 16, OLED_6X8, "Hello World!");	//6X8字体
	
	/*调用OLED功能函数后，必须调用OLED_Update，否则OLED将不会收到任何数据*/
	OLED_Update();
	
	while (1)
	{
		LED_ON();			//LED点亮
		Delay_ms(500);		//延时500ms
		LED_OFF();			//LED熄灭
		Delay_ms(500);		//延时500ms
		LED_Turn();			//LED亮灭状态取反
		Delay_ms(500);		//延时500ms
		LED_Turn();			//LED亮灭状态取反
		Delay_ms(500);		//延时500ms
	}
}
#endif

/*分级菜单：主界面、电磁时间常数测量、两路Ra/Ce测量、电流零点校准、电流闭环*/
/*按键引脚：K1-PB10，K2-PB11，K3-PA5，K4-PA4*/
/*IMU引脚：CS-PA15，SCK-PB3，MISO-PB4，MOSI-PB5，INT1-PB0，SCx-PB1*/
/*电流采样：PA2-左电机，PA3-右电机，由TIM3_TRGO在PWM周期中点触发，DMA搬运*/
/*菜单结构：K1进入Te Test（堵转测电磁时间常数，两路同时测），K2进入Ra/Ce Test（两路同时测）*/
/*          K3进入Current Ctrl（电流闭环，两轮同时控制），K4进入电流零点校准*/
/*          （速度闭环已回退：MENU_SL 与速度环 PI 全部移除，只保留测速和反电动势前馈）*/
/*电流环跑在DMA1通道1传输完成中断里，20kHz，与PWM同一节拍；编码器同在1kHz中断里，50ms读一次*/
/*Ra/Ce Test 一个界面测四样：RaL、RaR、CeL、CeR。两路电机始终吃同一个占空比，
  所以两路的参数是在同一批工况下测出来的，左右可以直接比较（以前右轮一直制动，只能测左轮）*/
/*    K1在“堵转测Ra”和“空载测Ce”两个阶段之间切换，K2/K3加减当前阶段的占空比，K4保存并返回*/
/*    Ra阶段：按住两轮不让它转，绕组只剩电阻压降，U=Ra·I，两路各算各的，不需要知道Ce*/
/*    Ce阶段：把车身抬起让两轮空转，用刚测出的Ra把电阻压降分出去：Ce=(U-I·Ra)/n
             Ra优先用本界面Ra阶段的实测值，没测过才退回额定2.15Ω*/
/*本次不显示IMU数据，但ISR仍按1kHz读取，姿态数据保留在AccRaw/GyroRaw中供后续使用*/
/*DS:Ce=Ea/(n*减速比)，Ea=Ua-Ia*Ra，n为输出轴rpm，乘减速比换成转子rpm；Ra优先用实测值*/
/*    Te:一阶系统i(t)=Iss*(1-e^(-t/τ))，电流升到稳态63.2%所用的时间就是τ=L/R。
          采样记录含100us RC，TC_Analyze先按τ=100us逆滤波，再算63.2%上升时间*/

/*---------------- 菜单状态 ----------------*/
#define MENU_MAIN	0			//上电初始界面
#define MENU_TC		1			//电磁时间常数测量，堵转，20kHz阶跃响应
#define MENU_RC		2			//两路电枢电阻与反电动势系数测量，堵转+空载两阶段
#define MENU_CAL	3			//电流零点校准
#define MENU_CC		4			//电流闭环控制，两轮共用一条指令

/*---------------- 测量用常量 ----------------*/
#define VBAT_V			12.6f		//供电电压，按占空比折算电枢平均电压
#define ENC_CPR			44.0f		//编码器磁铁转一圈的计数值
#define ENC_PERIOD_S	0.05f		//编码器读取周期，50ms
#define GEAR_RATIO		9.27666f	//减速比
#define ENC_TO_RPM		(60.0f / (ENC_CPR * ENC_PERIOD_S * GEAR_RATIO))	//每50ms计数值换算成输出轴rpm
#define TEST_PWM_MAX	50			//测量时占空比上限，防止堵转电流超过TB6612连续能力
#define TEST_PWM_STEP	5			//每次按键的占空比步进

/*电磁时间常数测试：20kHz采样的阶跃响应，缓冲10ms=200点*/
#define TC_RC_US		100			//电流采样RC时间常数；分析前按τ=100us逆滤波
#define TC_SETTLE_FROM	160			//取8~10ms这段平均作为稳态值Iss（约4~5个Te，已进平台）
#define TC_ISS_MIN		100			//Iss低于100mA说明占空比太小，本轮数据丢弃
#define TC_BRAKE_MS		20			//每轮测量前的制动时间，需大于5*Te
/*阶跃施加延迟：DMA中断在CNT≈CCR4+240处写CCR，新占空比要到下一个周期的CNT=0才加到绕组，
  延迟≈(PWM_ARR-(CCR4+240))*50us/PWM_ARR≈(3600-2040)*50/3600≈22us，从第0点算起*/
#define TC_LAG_US		22			//阶跃延迟，测量值要扣掉这一段
#define RA_NOMINAL		2.735f		//电枢电阻额定值，只在Ra阶段没测出时兜底（实测左2.65/右2.82，见 Motor.h）

/*---------------- 两路 Ra/Ce 测量用常量 ----------------*/
/*Ra 是堵转测出来的：占空比 D 时电枢平均电压 U=VBAT_V*D/100，绕组被按住不转，
  没有反电动势，U 全落在电阻上，Ra=U/I。实测值里含有驱动管压降与线阻，
  这正好是电流环和反电动势测速真正看到的“等效电阻”，不需要再修正*/
/*Ce 是空载测出来的：松开两轮，U=Ra·I+Ce·n，把 Ra·I 分出去就是反电动势，Ce=Ea/(n*减速比)*/
#define RC_STAGE_RA		0			//阶段0：堵转，测两路电枢电阻
#define RC_STAGE_CE		1			//阶段1：空载，测两路反电动势系数
#define RC_PWM_RA_DEF	10			//堵转阶段默认占空比，%，12.6V×10%/2.15Ω≈0.59A
#define RC_PWM_RA_MAX	15			//堵转阶段上限，%：最坏1.5Ω时也才1.26A，TB6612连续1.2A
#define RC_PWM_CE_DEF	30			//空载阶段默认占空比，%，空载电流只有0.1~0.2A；先用低一点，切过去不会猛冲
#define RC_PWM_CE_MAX	60			//空载阶段上限，%：空载电流小，只受空载转速限制；占空比越高Ce越准
#define RC_PWM_STEP		5			//每次按键的占空比步进，%
#define RC_SETTLE_RA	4			//切阶段/改占空比后丢弃的采样数，4×50ms=200ms，让100点电流平均填满
#define RC_SETTLE_CE	10			//空载阶段丢弃的采样数，10×50ms=0.5s，等电机转速稳定
#define RC_CE_N			10			//Ce 的平均窗口数，10×50ms=0.5s
#define RC_RA_IMIN		0.20f		//堵转电流下限，A；低于它说明占空比太小或轮子没按住
#define RC_CE_EA_MIN	0.20f		//反电动势下限，V；太小时U的误差会直接放大到Ce
#define RC_CE_NMIN		20.0f		//转速下限，输出轴rpm；太低时编码器量化误差占比过大

uint8_t KeyNum;
int8_t PWML, PWMR;					//左右电机PWM设定值，范围-100~100，0为短路制动
volatile int8_t TestPWM;			//Te测试界面左右轮共用的阶跃占空比，0~TEST_PWM_MAX
volatile uint8_t MenuState;			//当前菜单状态
volatile float CeSaved = 0.001055f;		//前馈用的反电动势系数，V/转子rpm，取两路实测平均
volatile int16_t TeSavedL = EMF_TE_US_L, TeSavedR = EMF_TE_US_R;	//已保存的左/右电磁时间常数，单位us
volatile int16_t TeLiveL = -1, TeLiveR = -1;	//本轮测出的左/右电磁时间常数，单位us
volatile int16_t IssLiveL, IssLiveR;			//本轮左/右阶跃响应的稳态电流，单位mA
int32_t TeAvgL = -1, TeAvgR = -1;				//左/右多轮平滑用的中间值，-1表示还没起步

/*两路 Ra/Ce 测量的状态与结果*/
volatile uint8_t RC_Stage;				//当前阶段：RC_STAGE_RA 或 RC_STAGE_CE
volatile uint8_t RC_Reset;				//1=阶段或占空比刚变，ISR清旧结果并重新等稳定
volatile int8_t PwmRA = RC_PWM_RA_DEF;	//堵转阶段占空比，%
volatile int8_t PwmCE = RC_PWM_CE_DEF;	//空载阶段占空比，%
volatile float RaLiveL = -1.0f, RaLiveR = -1.0f;	//本轮实测电枢电阻，Ω，-1表示无效
volatile float CeLiveL = -1.0f, CeLiveR = -1.0f;	//本轮实测反电动势系数，V/转子rpm，-1表示无效
float RaSavedL = 2.65f, RaSavedR = 2.82f;			//已保存的电枢电阻，K4写入，-1表示未测出
float CeSavedL = 0.00104f, CeSavedR = 0.00107f;		//已保存的反电动势系数，K4写入，-1表示未测出

/*下面几个只在1kHz中断的50ms分支里用，主循环不读，不必加volatile*/
uint8_t RC_Settle;						//切换后还要丢弃的采样拍数
float CeAccL, CeAccR;					//空载阶段的电流累加，A
int32_t EncAccL, EncAccR;				//空载阶段的编码器增量累加
uint16_t CeCnt;							//已累加的50ms窗口数

volatile int16_t EncL, EncR;			//编码器50ms增量，左TIM2、右TIM4
uint8_t EncDiv;						//编码器读取分频计数，50ms取一次
uint8_t IMUOK;
volatile int16_t AccRaw[3], GyroRaw[3];		//ISR写入、主循环读取，必须加volatile
volatile uint16_t ISRTime;					//ISR退出时的TIM1计数值，即ISR占用时间（us）
volatile uint8_t ISRError;					//ISR超时标志，1表示本次ISR执行超过1ms
volatile uint16_t CurSampleBuf_L[100],CurSampleBuf_R[100];
volatile uint8_t CurSampleIdx;
volatile float CurAvg_L, CurAvg_R;				//100点滑动平均后的电流值，单位A
volatile uint16_t CurAvgRaw_L, CurAvgRaw_R;		//100点滑动平均后的ADC原始值，用于零点校准
volatile int16_t CurInst_L, CurInst_R;			//瞬时电流值，单位mA，已减去运行时零点（右轮已取反）
int32_t CurSum_L, CurSum_R;						//滑动累加和，100×4095=409500，int32足够

/**
  * 函    数：电流滑动平均缓冲区复位
  * 参    数：无
  * 返 回 值：无
  * 说    明：用当前ADC读数把100点缓冲区填满，并把累加和置为对应值，
  *           这样从第一个中断开始滑动平均就是有效值，不必等100ms收敛
  */
void CurAvg_Reset(void)
{
	uint16_t RawL = ADC_GetRaw(ADC_CURRENT_LEFT);		//当前左电机ADC原始值
	uint16_t RawR = ADC_GetRaw(ADC_CURRENT_RIGHT);		//当前右电机ADC原始值
	uint8_t i;

	for (i = 0; i < 100; i ++)
	{
		CurSampleBuf_L[i] = RawL;						//缓冲区全部填成当前值
		CurSampleBuf_R[i] = RawR;
	}
	CurSum_L = (int32_t)RawL * 100;						//累加和与填满后的缓冲区一致
	CurSum_R = (int32_t)RawR * 100;
	CurSampleIdx = 0;									//下一次从第0个位置开始替换

	CurAvgRaw_L = RawL;
	CurAvgRaw_R = RawR;
	CurAvg_L = ADC_RawToCurrentA(ADC_CURRENT_LEFT,  CurAvgRaw_L);		//A，已减零点，右轮已取反
	CurAvg_R = ADC_RawToCurrentA(ADC_CURRENT_RIGHT, CurAvgRaw_R);
	CurInst_L = ADC_RawToCurrentmA(ADC_CURRENT_LEFT,  RawL);			//mA，已减零点
	CurInst_R = ADC_RawToCurrentmA(ADC_CURRENT_RIGHT, RawR);
}

/**
  * 函    数：分析单路20kHz阶跃响应，求电磁时间常数
  * 参    数：Buf     左或右的电流记录（会被原地逆滤波）
  * 参    数：IssOut  输出稳态电流，mA
  * 返 回 值：τ，us；无效返回 -1
  * 说    明：一阶系统 i(t)=Iss*(1-e^(-t/τ))，电流升到稳态值63.2%所用的时间就等于τ。
  *           记录先做100us RC逆滤波：x=y+τ/(2Ts)*(y[k+1]-y[k-1])，τ=100us、Ts=50us，
  *           即 x=y[k]+y[k+1]-y[k-1]。200点10ms已经录完，所谓“未来”样本就在RAM里，
  *           所以这里用中心三抽头，没有实时因果问题。
  *           稳态值取逆滤波后8~10ms这段平均（已进平台）；
  *           起点用固定第0点（阶跃前），不再用5%门限扫——慢τ时5%点会晚于第1拍，
  *           旧写法会把起点多扣一拍。最后扣掉阶跃到绕组的固定延迟22us。
  */
static int32_t TC_AnalyzeOne(volatile int16_t *Buf, volatile int16_t *IssOut)
{
	int32_t Sum = 0;
	int16_t Iss, Thr;
	uint16_t k, k63 = 0;
	int32_t Te;
	int32_t YPrev, YNow, YNext, Diff;

	/*1) 100us RC 逆滤波，原地改 Buf；两端点保留原值。*/
	YPrev = (int32_t)Buf[0];
	YNow  = (int32_t)Buf[1];
	for (k = 1; k < TC_BUF_LEN - 1; k ++)
	{
		YNext = (int32_t)Buf[k + 1];
		Diff  = YNext - YPrev;
		Buf[k] = (int16_t)(YNow + ((int32_t)TC_RC_US * Diff) / (2 * CL_TS_US));
		YPrev = YNow;
		YNow  = YNext;
	}

	/*2) 稳态值：逆滤波后8~10ms平均*/
	for (k = TC_SETTLE_FROM; k < TC_BUF_LEN; k ++) {Sum += Buf[k];}
	Iss = (int16_t)(Sum / (TC_BUF_LEN - TC_SETTLE_FROM));
	*IssOut = Iss;

	if (Iss < TC_ISS_MIN)				//电流太小，占空比不够，本轮作废
	{
		return -1;
	}

	/*3) 63.2%门限的首次跨越；第1点是阶跃后的第一个采样，第0点是阶跃前*/
	Thr = (int16_t)((int32_t)Iss * 632 / 1000);
	for (k = 1; k < TC_BUF_LEN; k ++)
	{
		if (Buf[k] >= Thr)
		{
			k63 = k;
			break;
		}
	}
	if (k63 == 0)							//整段都没到63.2%，记录太短或电流没起来
	{
		return -1;
	}

	/*4) (k63-1)个整拍 + 两拍之间线性插值，再扣阶跃延迟。
	     第0点在阶跃前，第1点在阶跃后28.3us；1拍=CL_TS_US*/
	Te = (int32_t)(k63 - 1) * CL_TS_US;
	if (Buf[k63] > Buf[k63 - 1])
	{
		Te += (int32_t)(Thr - Buf[k63 - 1]) * CL_TS_US
		      / (int32_t)(Buf[k63] - Buf[k63 - 1]);
	}
	Te -= TC_LAG_US;						//扣掉阶跃施加延迟

	if (Te < 5 || Te > (TC_BUF_LEN - 4) * CL_TS_US)	//超出记录能代表的范围，作废
	{
		return -1;
	}
	return Te;
}

/**
  * 函    数：分析左右两路阶跃响应，分别更新TeLiveL/TeLiveR
  * 参    数：无
  * 返 回 值：无
  * 说    明：两路各自平滑：新值只占1/8，压掉纹波与量化造成的逐轮跳动
  */
static void TC_Analyze(void)
{
	int32_t TeL = TC_AnalyzeOne(TC_Buf,  &IssLiveL);
	int32_t TeR = TC_AnalyzeOne(TC_BufR, &IssLiveR);

	if (TeL < 0)	{TeLiveL = -1;}
	else
	{
		if (TeAvgL < 0)	{TeAvgL = TeL;}
		else			{TeAvgL = (TeAvgL * 7 + TeL) / 8;}
		TeLiveL = (int16_t)TeAvgL;
	}

	if (TeR < 0)	{TeLiveR = -1;}
	else
	{
		if (TeAvgR < 0)	{TeAvgR = TeR;}
		else			{TeAvgR = (TeAvgR * 7 + TeR) / 8;}
		TeLiveR = (int16_t)TeAvgR;
	}
}

/**
  * 函    数：电枢电阻结果的慢速平滑
  * 参    数：Old 上一次的结果，<0表示还没有有效值
  * 参    数：New 本次算出的电阻，Ω
  * 返 回 值：平滑后的电阻，Ω
  * 说    明：每50ms算一次，新值只占1/8（τ=400ms），把窗口之间的随机跳动压下去；
  *           第一次有有效值时直接取它，避免从0慢慢爬上来
  */
static float RC_RaFilter(float Old, float New)
{
	if (Old < 0.0f)	{return New;}
	return (Old * 7.0f + New) * 0.125f;
}

/**
  * 函    数：取两路电枢电阻的平均值
  * 参    数：无
  * 返 回 值：平均值，Ω；两路都没测过则返回额定值RA_NOMINAL
  * 说    明：Te测试算电感 L=τ·Ra 用它；单路有效时就取有效的那一路
  */
static float RC_RaMean(void)
{
	if (RaSavedL > 0.0f && RaSavedR > 0.0f)	{return (RaSavedL + RaSavedR) * 0.5f;}
	if (RaSavedL > 0.0f)					{return RaSavedL;}
	if (RaSavedR > 0.0f)					{return RaSavedR;}
	return RA_NOMINAL;
}

/**
  * 函    数：取两路反电动势系数的平均值
  * 参    数：无
  * 返 回 值：平均值，V/转子rpm；两路都没测过则返回原来的CeSaved
  * 说    明：电流环的反电动势前馈只接受一个系数，两路各给一半权重；
  *           单路有效时就取有效的那一路（避免一路没测出来把前馈带偏）
  */
static float RC_CeMean(void)
{
	if (CeSavedL > 0.0f && CeSavedR > 0.0f)	{return (CeSavedL + CeSavedR) * 0.5f;}
	if (CeSavedL > 0.0f)					{return CeSavedL;}
	if (CeSavedR > 0.0f)					{return CeSavedR;}
	return CeSaved;
}

/**
  * 函    数：进入指定菜单
  * 参    数：State 目标菜单
  * 返 回 值：无
  * 说    明：进入测量界面时把占空比归零、累加器清空，保证界面显示从0重新开始
  */
void Menu_Enter(uint8_t State)
{
	/*Ra/Ce测量的状态先摆正，再切菜单：1kHz中断是按MenuState进来的，
	  先设RC_Reset再设MenuState，才不会有一拍拿上一轮的电流算出假电阻*/
	if (State == MENU_RC)
	{
		RC_Stage = RC_STAGE_RA;			//先测电阻：这一步需要按住两轮
		RC_Reset = 1;					//让ISR清旧结果、重新等稳定
		RaLiveL = -1.0f;  RaLiveR = -1.0f;	//上一轮的结果不带进这一轮
		CeLiveL = -1.0f;  CeLiveR = -1.0f;
	}

	MenuState = State;
	TestPWM = 0;
	TeLiveL = -1;  TeLiveR = -1;
	IssLiveL = 0;  IssLiveR = 0;
	TeAvgL = -1;   TeAvgR = -1;

	/*Ra/Ce测量的累加器一并清空，避免把上一个界面的残留带进来*/
	CeAccL = 0.0f;	CeAccR = 0.0f;
	EncAccL = 0;	EncAccR = 0;
	CeCnt = 0;		RC_Settle = 0;

	if (State == MENU_CC)
	{
		CurrentLoop_SetEnable(1);		//进入即接管电机，指令先给0（等价于零电流制动）
	}
	else
	{
		CurrentLoop_SetEnable(0);		//其余界面由主循环直接给占空比
	}

	if (State == MENU_TC)
	{
		TC_Stop();						//确保没有遗留的记录还在跑
		Motor_SetDuty(1, 0);			//先制动，阶跃由测量流程自己起
		Motor_SetDuty(2, 0);
	}

	if (State == MENU_RC)
	{
		Motor_SetDuty(1, 0);			//先短路制动，占空比由主循环下一轮给
		Motor_SetDuty(2, 0);
	}
}

/**
  * 函    数：返回主界面
  * 参    数：无
  * 返 回 值：无
  * 说    明：占空比归零即短路制动，PWML在下一轮主循环被刷成0
  */
void Menu_Quit(void)
{
	CurrentLoop_SetEnable(0);			//再关电流环，主循环才拿回电机控制权
	TC_Stop();							//停掉Te测试的20kHz记录
	TestPWM = 0;
	MenuState = MENU_MAIN;
}

int main(void)
{
	/*模块初始化*/
	OLED_Init();			//OLED初始化
	Key_Init();				//非阻塞式按键初始化

	IMUOK = LSM6DS3_Init();	//LSM6DS3初始化，返回1表示ID校验通过

	Motor_Init();			//电机初始化，内含PWM_Init，TIM3跑20kHz并输出ADC触发用的TRGO
	                        //上电即处于短路制动态
	Encoder_Init();			//编码器初始化：左TIM2(PA0/PA1)、右TIM4(PB6/PB7)

	ADC_CurrentInit();		//电流采样初始化，依赖TIM3的TRGO，必须在Motor_Init之后
	CurrentLoop_Init();		//电流环初始化：给DMA1通道1开传输完成中断（20kHz），必须在ADC之后
	CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);	//反电动势前馈系数，用Ra/Ce Test保存的Ce（唯一一次浮点）
	SpeedLoop_Init();		//测速变量清零（速度环已回退，本模块只供前馈用转速）
	CurAvg_Reset();			//滑动平均缓冲区用当前读数填满，避免上电后100ms内平均值偏小

	Timer_Init();			//定时器初始化，1ms定时中断一次（放在最后，保证前面模块都就绪）

	while (1)
	{
		OLED_Clear();				//先清显存，避免上一次的长字符串留下残影

		KeyNum = Key_GetNum();		//获取键码，松手瞬间返回一次

		/*---------------- 按键处理：只处理当前菜单对应的按键 ----------------*/
		switch (MenuState)
		{
			case MENU_MAIN:
				if (KeyNum == 1)		//K1：进入电磁时间常数测量
				{
					Menu_Enter(MENU_TC);
				}
				else if (KeyNum == 2)	//K2：进入两路Ra/Ce测量
				{
					Menu_Enter(MENU_RC);
				}
				else if (KeyNum == 3)	//K3：进入电流闭环控制
				{
					Menu_Enter(MENU_CC);
				}
				else if (KeyNum == 4)	//K4：进入电流零点校准
				{
					Menu_Enter(MENU_CAL);
				}
				break;

			case MENU_TC:
				if (KeyNum == 2)		//K2：占空比加5
				{
					if (TestPWM < TEST_PWM_MAX - TEST_PWM_STEP) {TestPWM += TEST_PWM_STEP;}
					else {TestPWM = TEST_PWM_MAX;}
				}
				else if (KeyNum == 3)	//K3：占空比减5
				{
					if (TestPWM > TEST_PWM_STEP) {TestPWM -= TEST_PWM_STEP;}
					else {TestPWM = 0;}
				}
				else if (KeyNum == 4)	//K4：保存并返回
				{
					if (TeLiveL > 0) {TeSavedL = TeLiveL;}	//没测出就不覆盖原值
					if (TeLiveR > 0) {TeSavedR = TeLiveR;}
					Menu_Quit();
				}
				break;

			case MENU_RC:
				if (KeyNum == 1)		//K1：在（堵转测Ra）和（空载测Ce）之间切换
				{
					if (RC_Stage == RC_STAGE_RA)	{RC_Stage = RC_STAGE_CE;}
					else							{RC_Stage = RC_STAGE_RA;}
					RC_Reset = 1;		//新阶段的结果从头开始，旧的显示值先清掉
				}
				else if (KeyNum == 2)	//K2：当前阶段占空比加5
				{
					if (RC_Stage == RC_STAGE_RA)
					{
						if (PwmRA < RC_PWM_RA_MAX) {PwmRA += RC_PWM_STEP;}
						if (PwmRA > RC_PWM_RA_MAX) {PwmRA = RC_PWM_RA_MAX;}
					}
					else
					{
						if (PwmCE < RC_PWM_CE_MAX) {PwmCE += RC_PWM_STEP;}
						if (PwmCE > RC_PWM_CE_MAX) {PwmCE = RC_PWM_CE_MAX;}
					}
					RC_Reset = 1;		//占空比变了，电流和转速都要重新稳定
				}
				else if (KeyNum == 3)	//K3：当前阶段占空比减5
				{
					if (RC_Stage == RC_STAGE_RA)
					{
						if (PwmRA > RC_PWM_STEP) {PwmRA -= RC_PWM_STEP;}
						else                     {PwmRA = RC_PWM_STEP;}
					}
					else
					{
						if (PwmCE > RC_PWM_STEP) {PwmCE -= RC_PWM_STEP;}
						else                     {PwmCE = RC_PWM_STEP;}
					}
					RC_Reset = 1;
				}
				else if (KeyNum == 4)	//K4：保存并返回
				{
					if (RaLiveL > 0.0f) {RaSavedL = RaLiveL;}	//没测出的那一路不覆盖原值
					if (RaLiveR > 0.0f) {RaSavedR = RaLiveR;}
					if (CeLiveL > 0.0f) {CeSavedL = CeLiveL;}
					if (CeLiveR > 0.0f) {CeSavedR = CeLiveR;}

					CeSaved = RC_CeMean();						//前馈只有一个系数，取两路平均
					CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);	//前馈系数跟着更新
					Menu_Quit();
				}
				break;

			case MENU_CC:
				if (KeyNum == 2)	//K2：电流指令加100mA
				{
					if (CurRef < CL_REF_MAX - CL_REF_STEP) {CurRef += CL_REF_STEP;}
					else {CurRef = CL_REF_MAX;}
				}
				else if (KeyNum == 3)	//K3：电流指令减100mA
				{
					if (CurRef > -CL_REF_MAX + CL_REF_STEP) {CurRef -= CL_REF_STEP;}
					else {CurRef = -CL_REF_MAX;}
				}
				else if (KeyNum == 4)	//K4：退出
				{
					Menu_Quit();
				}
				break;

			case MENU_CAL:
				if (KeyNum == 2)		//K2：把当前100点平均当作零电流基准
				{
					ADC_SetZero(ADC_CURRENT_LEFT,  CurAvgRaw_L);
					ADC_SetZero(ADC_CURRENT_RIGHT, CurAvgRaw_R);
				}
				else if (KeyNum == 4)	//K4：返回
				{
					Menu_Quit();
				}
				break;
		}

		/*---------------- 输出：只有测量界面才给占空比，其余一律制动 ----------------*/
		/*电流/速度控制界面例外：CCR由20kHz的电流环中断每拍直接写，主循环不得再写，否则会互抢*/
		if (MenuState == MENU_CC)
		{
			PWML = 0;				//仅同步变量，不参与输出
			PWMR = 0;
		}
		else if (MenuState == MENU_TC)
		{
			PWML = 0;				//Te Test由测量流程直接写CCR，主循环不得再覆盖
			PWMR = 0;
		}
		else if (MenuState == MENU_RC)
		{
			/*两路吃同一个占空比：堵转阶段两个轮子都被按住，空载阶段两个轮子都悬空，
			  所以两路的电阻/反电动势是同一批工况下测出来的*/
			if (RC_Stage == RC_STAGE_RA)
			{
				PWML = PwmRA;
				PWMR = PwmRA;
			}
			else
			{
				PWML = PwmCE;
				PWMR = PwmCE;
			}

			Motor_SetPWM(1, PWML);
			Motor_SetPWM(2, PWMR);
		}
		else
		{
			PWML = 0;				//主界面和校准界面一律短路制动
			PWMR = 0;

			Motor_SetPWM(1, PWML);
			Motor_SetPWM(2, PWMR);
		}

		/*---------------- 电磁时间常数测量：每轮约30ms，连续重复 ----------------*/
		/*思路：先短路制动让电流归零 -> 在同一个20kHz采样拍上施加阶跃并开始记录
		        -> 录满10ms（200点）后由TC_Analyze求63.2%上升时间 -> 立刻制动，进入下一轮
		  注意：这是堵转测量，测试期间必须把两轮按住，否则反电动势会把电流压下去*/
		if (MenuState == MENU_TC)
		{
			uint8_t Guard = 0;

			TC_Stop();						//先停掉上一轮可能还在跑的记录
			Motor_SetDuty(1, 0);			//两轮短路制动，让电流衰减到0
			Motor_SetDuty(2, 0);
			Delay_ms(TC_BRAKE_MS);			//等电流衰减完，需大于5*Te

			TC_Start(TestPWM);				//下一拍同时给两轮施加阶跃并开始记录
			while (TC_Done == 0 && Guard < 20)	//录满需10ms，留20ms超时，防止DMA没跑时死等
			{
				Delay_ms(1);
				Guard ++;
			}
			if (TC_Done) {TC_Analyze();}	//求左右τ，写TeLiveL/R、IssLiveL/R
			else         {TeLiveL = -1; TeLiveR = -1;}	//没录满，本轮作废

			Motor_SetDuty(1, 0);			//本轮结束两轮立即制动
			Motor_SetDuty(2, 0);
		}

		/*---------------- 显示 ----------------*/
		if (MenuState == MENU_MAIN)
		{
			OLED_Printf(0, 0,  OLED_8X16, "Balance Car v1.0");
			OLED_Printf(0, 16, OLED_6X8,  "K1: Te Test");
			OLED_Printf(0, 24, OLED_6X8,  "K2: Ra/Ce Test");
			OLED_Printf(0, 32, OLED_6X8,  "K3: Current Ctrl");
			OLED_Printf(0, 40, OLED_6X8,  "K4: Current Cal");

			/*已保存的电机参数，-1表示还没测出*/
			if (TeSavedL > 0 && TeSavedR > 0)
				{OLED_Printf(0, 48, OLED_6X8, "Te%4d/%4d", TeSavedL, TeSavedR);}
			else if (TeSavedL > 0)	{OLED_Printf(0, 48, OLED_6X8, "Te%4d/ --", TeSavedL);}
			else if (TeSavedR > 0)	{OLED_Printf(0, 48, OLED_6X8, "Te --/%4d", TeSavedR);}
			else					{OLED_Printf(0, 48, OLED_6X8, "Te --/ --");}

			if (RaSavedL > 0.0f && RaSavedR > 0.0f) {OLED_Printf(66, 48, OLED_6X8, "R%.2f/%.2f", RaSavedL, RaSavedR);}
			else if (RaSavedL > 0.0f)				{OLED_Printf(66, 48, OLED_6X8, "R%.2f/ --", RaSavedL);}
			else if (RaSavedR > 0.0f)				{OLED_Printf(66, 48, OLED_6X8, "R --/%.2f", RaSavedR);}
			else									{OLED_Printf(66, 48, OLED_6X8, "R --/--");}
			if (CeSavedL > 0.0f && CeSavedR > 0.0f) {OLED_Printf(0, 56, OLED_6X8, "Ce%.5f/%.5f", CeSavedL, CeSavedR);}
			else if (CeSavedL > 0.0f)               {OLED_Printf(0, 56, OLED_6X8, "Ce%.5f/ --", CeSavedL);}
			else if (CeSavedR > 0.0f)               {OLED_Printf(0, 56, OLED_6X8, "Ce --/%.5f", CeSavedR);}
			else                                    {OLED_Printf(0, 56, OLED_6X8, "Ce --/--");}
		}
		else if (MenuState == MENU_TC)
		{
			/*L=τ*Ra，单位mH；两路各用各自保存的Ra，没存过才退回可用值*/
			float RaL = (RaSavedL > 0.0f) ? RaSavedL : RC_RaMean();
			float RaR = (RaSavedR > 0.0f) ? RaSavedR : RC_RaMean();
			float LL = (TeLiveL > 0) ? (float)TeLiveL * 1e-6f * RaL * 1000.0f : 0.0f;
			float LR = (TeLiveR > 0) ? (float)TeLiveR * 1e-6f * RaR * 1000.0f : 0.0f;

			OLED_Printf(0,  0, OLED_6X8, "Te Test  PWM%+03d", TestPWM);
			OLED_Printf(0,  8, OLED_6X8, "Block both wheels!");
			OLED_Printf(0, 16, OLED_6X8, "Iss%4d/%4d", IssLiveL, IssLiveR);
			if (TeLiveL > 0 && TeLiveR > 0)
				{OLED_Printf(0, 24, OLED_6X8, "tau%4d/%4d", TeLiveL, TeLiveR);}
			else if (TeLiveL > 0)	{OLED_Printf(0, 24, OLED_6X8, "tau%4d/ --", TeLiveL);}
			else if (TeLiveR > 0)	{OLED_Printf(0, 24, OLED_6X8, "tau --/%4d", TeLiveR);}
			else					{OLED_Printf(0, 24, OLED_6X8, "tau  --/ --");}

			if (TeLiveL > 0 && TeLiveR > 0)
				{OLED_Printf(0, 32, OLED_6X8, "L%5.3f/%5.3f", LL, LR);}
			else if (TeLiveL > 0)	{OLED_Printf(0, 32, OLED_6X8, "L%5.3f/ --", LL);}
			else if (TeLiveR > 0)	{OLED_Printf(0, 32, OLED_6X8, "L --/%5.3f", LR);}
			else					{OLED_Printf(0, 32, OLED_6X8, "L  --/ --");}

			OLED_Printf(0, 40, OLED_6X8, "RCinv=%3dus", TC_RC_US);

			OLED_Printf(0, 48, OLED_6X8, "K2:+5  K3:-5");
			OLED_Printf(0, 56, OLED_6X8, "K4:Save And Quit");
		}
		else if (MenuState == MENU_RC)
		{
			int8_t Pwm = (RC_Stage == RC_STAGE_RA) ? PwmRA : PwmCE;	//当前阶段的占空比
			float  Ua  = VBAT_V * (float)Pwm / 100.0f;				//电枢平均电压

			if (RC_Stage == RC_STAGE_RA)
			{
				OLED_Printf(0,  0, OLED_6X8, "Ra Test Hold Wheels!");
				OLED_Printf(0,  8, OLED_6X8, "PWM%+03d  Ua=%5.2fV", Pwm, Ua);
				OLED_Printf(0, 16, OLED_6X8, "IL=%4dmA  IR=%4dmA",
				            (int)(CurAvg_L * 1000.0f), (int)(CurAvg_R * 1000.0f));	//Ra用的就是这个100点平均值

				/*电路上两轮完全独立，各用各的电流算，两路共用同一个占空比*/
				if (RaLiveL > 0.0f && RaLiveR > 0.0f)
				{
					OLED_Printf(0, 24, OLED_6X8, "RaL%.2f RaR%.2f Ohm", RaLiveL, RaLiveR);
				}
				else if (RaLiveL > 0.0f)	{OLED_Printf(0, 24, OLED_6X8, "RaL%.2f RaR --", RaLiveL);}
				else if (RaLiveR > 0.0f)	{OLED_Printf(0, 24, OLED_6X8, "RaL -- RaR%.2f", RaLiveR);}
				else						{OLED_Printf(0, 24, OLED_6X8, "RaL -- RaR --");}

				/*上一轮保存的值，来回切阶段时可以对照有没有漂*/
				if (RaSavedL > 0.0f && RaSavedR > 0.0f)	{OLED_Printf(0, 32, OLED_6X8, "SvL%.2f SvR%.2f", RaSavedL, RaSavedR);}
				else									{OLED_Printf(0, 32, OLED_6X8, "Sv --");}

				OLED_Printf(0, 48, OLED_6X8, "K1:CeStage K2:+K3:-");
				OLED_Printf(0, 56, OLED_6X8, "K4:Save And Quit");
			}
			else
			{
				OLED_Printf(0,  0, OLED_6X8, "Ce Test Lift Wheels!");
				OLED_Printf(0,  8, OLED_6X8, "PWM%+03d  Ua=%5.2fV", Pwm, Ua);
				OLED_Printf(0, 16, OLED_6X8, "nL=%4d nR=%4d rpm",
				            (int)((float)EncL * ENC_TO_RPM), (int)((float)EncR * ENC_TO_RPM));

				/*Ce=Ea/(n*减速比)，单位V/转子rpm；两路各自用自己那一路的Ra*/
				if (CeLiveL > 0.0f)	{OLED_Printf(0, 24, OLED_6X8, "CeL%.6f", CeLiveL);}
				else				{OLED_Printf(0, 24, OLED_6X8, "CeL --");}
				if (CeLiveR > 0.0f)	{OLED_Printf(0, 32, OLED_6X8, "CeR%.6f", CeLiveR);}
				else				{OLED_Printf(0, 32, OLED_6X8, "CeR --");}

				if (CeSavedL > 0.0f && CeSavedR > 0.0f)	{OLED_Printf(0, 40, OLED_6X8, "SvCe%.5f/%.5f", CeSavedL, CeSavedR);}
				else									{OLED_Printf(0, 40, OLED_6X8, "SvCe --");}

				OLED_Printf(0, 48, OLED_6X8, "K1:RaStage K2:+K3:-");
				OLED_Printf(0, 56, OLED_6X8, "K4:Save And Quit");
			}
		}
		else if (MenuState == MENU_CC)
		{
			/*CurRef/CurAct单位mA，CurDuty是20kHz电流环本拍写入的CCR*/
			OLED_Printf(0,  0, OLED_6X8, "Press K2 and K3");
			OLED_Printf(0,  8, OLED_6X8, "CurRef:L%+05d R%+05d", CurRef, CurRef);
			OLED_Printf(0, 16, OLED_6X8, "CurAct:L%+05d R%+05d", CurActL, CurActR);
			OLED_Printf(0, 24, OLED_6X8, "FF    :L%+05d R%+05d", CurFfL, CurFfR);
			OLED_Printf(0, 32, OLED_6X8, "CCR   :L%+05d R%+05d", CurDutyL, CurDutyR);
			OLED_Printf(0, 40, OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 48, OLED_6X8, "K2:+100 K3:-100");	
			OLED_Printf(0, 56, OLED_6X8, "K4:Quit");
		}
		else	/*MENU_CAL*/
		{
			OLED_Printf(0, 0,  OLED_6X8, "Current Cal");
			OLED_Printf(0, 8,  OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 16, OLED_6X8, "AVG%+5.2f%+5.2f A", CurAvg_L, CurAvg_R);
			OLED_Printf(0, 24, OLED_6X8, "DEV%+03d%+03d",
			            ADC_RawToDeltaLSB(ADC_CURRENT_LEFT,  CurAvgRaw_L),
			            ADC_RawToDeltaLSB(ADC_CURRENT_RIGHT, CurAvgRaw_R));
			OLED_Printf(0, 32, OLED_6X8, "ZRO%04d %04d", ADC_CurrentZero[ADC_CURRENT_LEFT], ADC_CurrentZero[ADC_CURRENT_RIGHT]);
			OLED_Printf(0, 48, OLED_6X8, "K2:Set Zero");
			OLED_Printf(0, 56, OLED_6X8, "K4:Save And Quit");
		}

		/*OLED更新*/
		OLED_Update();
	}
}

void TIM1_UP_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		/*定时中断函数1ms自动执行一次*/
		/*进入中断后立刻清标志位，这样退出前再查标志，就能判断ISR是否执行超时*/
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		Key_Tick();			//调用按键模块的Tick函数，内部20ms采样一次

		/*转速平滑：50ms的实测转速是阶梯量，1ms一次的一阶平滑把它摊开，
		  供20kHz电流环算反电动势前馈（时间常数8ms，远快于速度环）*/
		SpeedLoop_FilterTick();

		if (IMUOK)			//IMU初始化成功才读取，避免对空总线发SPI
		{
			/*1kHz读一次IMU，一次突发读12字节，9MHz下约11.6us*/
			/*本次不显示，但保持读取，后续姿态环可直接用*/
			LSM6DS3_ReadAxes(AccRaw, GyroRaw);
		}

		/*电流采样与100点滑动平均：1kHz进入一次，每次替换CurSampleIdx位置上最旧的样本，
		  用“加新值、减旧值”的方式维护累加和，避免每次都循环100次求和*/
		{
			uint16_t RawL = ADC_GetRaw(ADC_CURRENT_LEFT);	//DMA已在20kHz后台刷新，这里直接取最新值
			uint16_t RawR = ADC_GetRaw(ADC_CURRENT_RIGHT);

			CurSum_L += (int32_t)RawL - (int32_t)CurSampleBuf_L[CurSampleIdx];	//先减掉将被覆盖的旧样本
			CurSum_R += (int32_t)RawR - (int32_t)CurSampleBuf_R[CurSampleIdx];
			CurSampleBuf_L[CurSampleIdx] = RawL;			//再把新样本填进去
			CurSampleBuf_R[CurSampleIdx] = RawR;

			/*瞬时电流：直接用本次读到的原始值换算，反映的是当前这一个采样点*/
			CurInst_L = ADC_RawToCurrentmA(ADC_CURRENT_LEFT,  RawL);
			CurInst_R = ADC_RawToCurrentmA(ADC_CURRENT_RIGHT, RawR);		//右轮已在ADC层取反

			CurAvgRaw_L = (uint16_t)(CurSum_L / 100);		//100点平均值，仍为ADC原始值
			CurAvgRaw_R = (uint16_t)(CurSum_R / 100);

			/*换算成电流单位A：1LSB=1.6113mA，零点取可校准的运行时零点，右轮取反*/
			CurAvg_L = ADC_RawToCurrentA(ADC_CURRENT_LEFT,  CurAvgRaw_L);
			CurAvg_R = ADC_RawToCurrentA(ADC_CURRENT_RIGHT, CurAvgRaw_R);

			CurSampleIdx ++;								//环形缓冲区指针后移
			if (CurSampleIdx >= 100) {CurSampleIdx = 0;}	//到尾部回到开头
		}

		/*反电动势测速：每1ms用本拍电流和当前CCR算一次，结果存 EmfSpdL/EmfSpdR*/
		GetSpeed_FromEMF(1, CurInst_L);
		GetSpeed_FromEMF(2, CurInst_R);

		/*编码器：每50ms取一次增量，50ms/次足够测速，1kHz里不必每拍都读*/
		EncDiv ++;
		if (EncDiv >= 50)
		{
			EncDiv = 0;
			EncL = Encoder_Get(1);			//左电机，TIM2
			EncR = Encoder_Get(2);			//右电机，TIM4

			/*速度环：换算转速、执行PI、写CurRef（未使能时只更新实测值）*/
			SpeedLoop_Update(EncL, EncR);

			/*---------- 两路 Ra/Ce 测量：50ms 一拍 ----------*/
			/*Ra阶段：堵转，绕组没有反电动势，U=Ra·I；U由当前占空比按母线电压折算，
			         电流取100点滑动平均（100ms），两路各用各的电流，互不影响；
			         结果做1/8慢速平滑，压掉窗口之间的跳动
			  Ce阶段：空载，先累加RC_CE_N个50ms窗口（0.5s）求平均，再算
			         Ce=(U-I·Ra)/(n·减速比)；n取绝对值，因为两轮编码器的计数方向相反；
			         Ra优先用本界面Ra阶段的实测值，没测过才退回额定2.15Ω*/
			if (MenuState == MENU_RC)
			{
				if (RC_Reset)						//主循环刚切了阶段或改了占空比
				{
					RC_Reset = 0;
					RC_Settle = (RC_Stage == RC_STAGE_RA) ? RC_SETTLE_RA : RC_SETTLE_CE;
					CeAccL = 0.0f;	CeAccR = 0.0f;
					EncAccL = 0;	EncAccR = 0;
					CeCnt = 0;

					/*换阶段时把本阶段的显示值清掉，避免看着旧数字以为新数据已经出来了*/
					if (RC_Stage == RC_STAGE_RA)	{RaLiveL = -1.0f;  RaLiveR = -1.0f;}
					else							{CeLiveL = -1.0f;  CeLiveR = -1.0f;}
				}
				else if (RC_Settle > 0)
				{
					RC_Settle --;					//等电流平均填满（Ra）或等转速稳下来（Ce）
				}
				else if (RC_Stage == RC_STAGE_RA)
				{
					float Ua = VBAT_V * (float)PwmRA / 100.0f;		//电枢平均电压
					float IL = (CurAvg_L < 0.0f) ? -CurAvg_L : CurAvg_L;
					float IR = (CurAvg_R < 0.0f) ? -CurAvg_R : CurAvg_R;

					/*电流太小说明占空比不够或轮子没按住（空转时电流只有0.1~0.2A），
					  这时候 U/I 没有意义，宁可显示 -- 也不给假数据*/
					if (IL >= RC_RA_IMIN)	{RaLiveL = RC_RaFilter(RaLiveL, Ua / IL);}
					else					{RaLiveL = -1.0f;}

					if (IR >= RC_RA_IMIN)	{RaLiveR = RC_RaFilter(RaLiveR, Ua / IR);}
					else					{RaLiveR = -1.0f;}
				}
				else
				{
					int32_t NL, NR;
					float   IL, IR, nL, nR, Ua, RaL, RaR, EaL, EaR;

					CeAccL += CurAvg_L;				//带符号累加，正转驱动时为正
					CeAccR += CurAvg_R;
					EncAccL += EncL;
					EncAccR += EncR;
					CeCnt ++;

					if (CeCnt >= RC_CE_N)
					{
						IL = CeAccL / (float)RC_CE_N;
						IR = CeAccR / (float)RC_CE_N;
						NL = (EncAccL < 0) ? -EncAccL : EncAccL;
						NR = (EncAccR < 0) ? -EncAccR : EncAccR;
						nL = (float)NL / (float)RC_CE_N * ENC_TO_RPM;	//输出轴rpm
						nR = (float)NR / (float)RC_CE_N * ENC_TO_RPM;
						Ua = VBAT_V * (float)PwmCE / 100.0f;

						RaL = (RaLiveL > 0.0f) ? RaLiveL : RA_NOMINAL;
						RaR = (RaLiveR > 0.0f) ? RaLiveR : RA_NOMINAL;
						EaL = Ua - IL * RaL;							//Ea=U-I·Ra
						EaR = Ua - IR * RaR;

						if (EaL > RC_CE_EA_MIN && nL > RC_CE_NMIN)	{CeLiveL = EaL / (nL * GEAR_RATIO);}
						else										{CeLiveL = -1.0f;}
						if (EaR > RC_CE_EA_MIN && nR > RC_CE_NMIN)	{CeLiveR = EaR / (nR * GEAR_RATIO);}
						else										{CeLiveR = -1.0f;}

						CeAccL = 0.0f;	CeAccR = 0.0f;
						EncAccL = 0;	EncAccR = 0;
						CeCnt = 0;
					}
				}
			}
		}

		/*退出前再次检查标志位：若已置1，说明本次ISR执行时间超过了1ms，发生了中断重叠*/
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			ISRError = 1;							//标记中断重叠
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);	//清标志，避免中断连续触发导致主函数饿死
		}

		/*退出前读取计数器的值，此值即ISR占用时间（TIM1计数时钟1MHz，1个计数=1us）*/
		/*注意该值包含中断响应延迟，比实际代码耗时要大1~2us*/
		ISRTime = TIM_GetCounter(TIM1);
	}
}

/*直流电机和编码器测试*/
/*下载此段程序后，按下K1，左电机速度增加，按下K2，左电机速度减小*/
/*按下K3，右电机速度增加，按下K4，右电机速度减小*/
/*OLED会显示左右电机的PWM值和编码器测量得到的实际速度值*/
//uint8_t KeyNum;
//int8_t PWML, PWMR;
//float SpeedL, SpeedR;

//int main(void)
//{
//	/*模块初始化*/
//	OLED_Init();		//OLED初始化
//	Key_Init();			//非阻塞式按键初始化
//	Motor_Init();		//电机初始化
//	Encoder_Init();		//编码器初始化
//	
//	Timer_Init();		//定时器初始化，1ms定时中断一次
//	
//	while (1)
//	{
//		KeyNum = Key_GetNum();		//获取键码
//		if (KeyNum == 1)			//如果K1按下
//		{
//			PWML += 10;				//左电机PWM加10
//		}
//		if (KeyNum == 2)			//如果K2按下
//		{
//			PWML -= 10;				//左电机PWM减10
//		}
//		if (KeyNum == 3)			//如果K3按下
//		{
//			PWMR += 10;				//右电机PWM加10
//		}
//		if (KeyNum == 4)			//如果K4按下
//		{
//			PWMR -= 10;				//右电机PWM减10
//		}
//		
//		/*电机设定PWM，将PWML和PWMR变量的值给电机*/
//		Motor_SetPWM(1, PWML);		//1表示左电机，设定为PWML
//		Motor_SetPWM(2, PWMR);		//2表示右电机，设定为PWMR
//		
//		/*OLED显示*/
//		OLED_Printf(0, 0, OLED_8X16, "PWML:%+04d", PWML);		//显示左轮的PWM
//		OLED_Printf(0, 16, OLED_8X16, "PWMR:%+04d", PWMR);		//显示右轮的PWM
//		OLED_Printf(0, 32, OLED_8X16, "SpdL:%+06.2f", SpeedL);	//显示左轮的速度
//		OLED_Printf(0, 48, OLED_8X16, "SpdR:%+06.2f", SpeedR);	//显示右轮的速度
//		
//		/*OLED更新*/
//		OLED_Update();
//	}
//}

//void TIM1_UP_IRQHandler(void)
//{
//	static uint16_t Count;
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		/*定时中断函数1ms自动执行一次*/
//
//		Key_Tick();				//调用按键模块的Tick函数，用于驱动按键模块工作
//		
//		Count ++;				//使用Count变量计次进行分频
//		if (Count >= 50)		//计次到达50后，进入一次if，即50ms进一次if
//		{
//			Count = 0;			//Count清零，以便下一个周期的计数
//			
//			/*获取编码器的计次值增量，并计算电机旋转速度*/
//			/*Encoder_Get函数，可以获取两次读取编码器的计次值增量*/
//			/*编码器磁铁旋转一圈，计次增量为44，编码器读取间隔是50ms（0.05s）*/
//			/*因此磁铁旋转速度 = 计次增量 / 44 / 0.05，单位是转每秒*/
//			/*平衡车使用的电机带有减速箱，减速比为9.27666*/
//			/*因此电机输出轴旋转速度 = 磁铁旋转速度 / 9.27666，单位是转每秒*/
//			SpeedL = Encoder_Get(1) / 44.0 / 0.05 / 9.27666;		//左轮旋转速度
//			SpeedR = Encoder_Get(2) / 44.0 / 0.05 / 9.27666;		//右轮旋转速度
//		}
//		
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//	}
//}

/*串口和蓝牙串口测试*/
/*下载此段程序后，复位瞬间，串口和蓝牙串口会发送HelloWorld字符串*/
/*随后，串口收到一个字节后，会在OLED上显示这个字节数据*/
/*蓝牙串口收到一个方括号包裹的文本数据包后，会在OLED上显示这个数据包内容*/
//int main(void)
//{
//	/*模块初始化*/
//	OLED_Init();		//OLED初始化
//	Serial_Init();		//串口初始化，波特率9600
//	BlueSerial_Init();	//蓝牙串口初始化，波特率9600
//	
//	/*串口发送HelloWorld字符串*/
//	Serial_SendString("Hello");
//	Serial_Printf("World");
//	
//	/*蓝牙串口发送HelloWorld字符串*/
//	BlueSerial_SendString("hello");
//	BlueSerial_Printf("world");
//	
//	while (1)
//	{
//		if (Serial_GetRxFlag() == 1)				//串口收到一个字节
//		{
//			uint8_t RxData = Serial_GetRxData();	//获取这个字节数据
//			
//			OLED_Printf(0, 0, OLED_8X16, "RxData:%02X", RxData);	//OLED上显示这个字节数据
//			OLED_Update();
//		}
//		
//		if (BlueSerial_RxFlag == 1)					//蓝牙串口收到一个方括号包裹的文本数据包
//		{
//			OLED_Printf(0, 16, OLED_8X16, "%s", BlueSerial_RxPacket);	//OLED上显示这个数据包内容
//			OLED_Update();
//			
//			BlueSerial_RxFlag = 0;					//处理完成后，标志位置0，允许接收下一个数据包
//		}
//	}
//}
