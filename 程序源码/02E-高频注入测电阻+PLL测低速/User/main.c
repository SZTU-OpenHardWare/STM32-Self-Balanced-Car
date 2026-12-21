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
#include "ResistanceEstimator.h"
#include "SpeedEstimator.h"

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

/*分级菜单：主界面、R Estimate（高频注入测电阻）、速度控制、电流闭环、电流零点校准*/
/*按键引脚：K1-PB10，K2-PB11，K3-PA5，K4-PA4*/
/*IMU引脚：CS-PA15，SCK-PB3，MISO-PB4，MOSI-PB5，INT1-PB0，SCx-PB1*/
/*电流采样：PA2-左电机，PA3-右电机，由TIM3_TRGO在PWM周期中点触发，DMA搬运*/
/*菜单结构：K1进入R Estimate（500Hz注入，同时测左右轮R），K2进入Speed Ctrl，K3进入Current Ctrl*/
/*          K4进入Current Cal；R Estimate内部K4退出，其余按键盘不动作*/
/*          （K2原为Ce Test；现在K1用于高频注入测电阻，R估计期间速度环关闭）*/
/*电流环跑在DMA1通道1传输完成中断里，20kHz，与PWM同一节拍；编码器同在1kHz中断里，50ms读一次*/
/*Te/Ce测试界面用K2、K3加减左轮占空比，K4保存并返回主界面；测试期间右轮始终保持短路制动*/
/*本次不显示IMU数据，但ISR仍按1kHz读取，姿态数据保留在AccRaw/GyroRaw中供后续使用*/
/*DS:Ce=Ea/(n*减速比)，Ea=Ua-Ia*Ra，Ra取额定2.15Ω；n为输出轴rpm，乘减速比换成转子rpm*/
/*    Te:一阶系统i(t)=Iss*(1-e^(-t/τ))，电流升到稳态63.2%所用的时间就是τ=L/R*/

/*---------------- 菜单状态 ----------------*/
#define MENU_MAIN	0			//上电初始界面
#define MENU_TC		1			//电磁时间常数测量，堵转，20kHz阶跃响应
#define MENU_SPD_CTRL		2	//速度电流双闭环
#define MENU_CAL	3			//电流零点校准
#define MENU_CUR_CTRL		4			//电流闭环控制，两轮共用一条指令
#define MENU_R_TEST		5			//高频注入测电阻，电流环闭环、速度环关闭

/*---------------- 测量用常量 ----------------*/
#define VBAT_V			12.6f		//供电电压，按占空比折算电枢平均电压
#define ENC_CPR			44.0f		//编码器磁铁转一圈的计数值
#define ENC_PERIOD_S	0.05f		//编码器读取周期，50ms
#define GEAR_RATIO		9.27666f	//减速比
#define ENC_TO_RPM		(60.0f / (ENC_CPR * ENC_PERIOD_S * GEAR_RATIO))	//每50ms计数值换算成输出轴rpm

uint8_t KeyNum;
int8_t PWML, PWMR;					//左右电机PWM设定值，范围-100~100，0为短路制动
volatile int8_t TestPWM;			//测试界面的左轮占空比，0~TEST_PWM_MAX
volatile uint8_t MenuState;			//当前菜单状态
volatile float CeSaved = 0.001055f;		//已保存的反电动势系数，单位V/rpm（按转子转速），-1表示未测出
volatile int16_t TeSaved = EMF_TE_US_L;	//已保存的左轮电磁时间常数，单位us
volatile int16_t TeLive = -1;			//本轮测出的电磁时间常数，单位us
volatile int16_t IssLive;				//本轮阶跃响应的稳态电流，单位mA
int32_t TeAvg = -1;					//多轮平滑用的中间值，-1表示还没起步
volatile float CeLive = -1.0f;		//本次测量的实时反电动势系数
float CeSum;						//累加和，用于多点平均
uint16_t CeCnt;					//累加次数

uint8_t EncDiv;						//编码器分频计数，50ms一拍
uint8_t SpdDiv;						//速度环分频计数，10ms一拍
volatile int16_t EncL, EncR;			//编码器50ms增量，左TIM2、右TIM4，仅作显示对比基准
#define SER_PERIOD_MS	45			//示波帧发送节拍，45ms≈22Hz；六列帧在9600下占37.5~43.8ms，再快会连帧被丢
uint8_t SerDiv;						//示波帧发送分频计数，1ms中断里累加，满25ms发一次
volatile uint16_t SerTxCnt;			//示波帧启动成功的累计次数，主界面显示，用来判断中断里到底有没有在发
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

/*---------------- PLL低速观测：只显示/发串口，不进入速度闭环 ----------------*/
static ResistanceEstimator_t ResL, ResR;		//R的慢直流/交流分离
static SpeedEstimator_t PllL, PllR;				//两轮各自的PLL
volatile int16_t PllSpdL, PllSpdR;				//PLL估算的输出轴转速，rpm，仅观测
volatile uint8_t PllValidL, PllValidR;			//1=当前R_ac幅值足够

/*PLL播种兜底：EMF+HF在100rpm以内与编码器测速接近，PLL长时间无法靠
  R_ac过零粗捕获播种时，用SpdAct给NCO一个初值，避免输出大段为0。
  播种只给初值，之后的鉴相/频率跟踪仍只用R_ac；设为0则恢复纯R_ac捕获。*/
#define PLL_EMF_SEED_ENABLE		1
#define PLL_EMF_SEED_MIN_RPM	5		//低于此转速不用EMF播种，交给过零粗捕获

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
  * 函    数：算 EMF 相对编码器的百分比误差，避免除零
  * 参    数：Ref    编码器转速，rpm（分母）
  * 参    数：Est    EMF+高频注入测速，rpm
  * 参    数：Valid  输出，1=有效，0=编码器为0不计算
  * 返 回 值：百分比误差，正=EMF偏高；编码器为0时返回0且Valid=0
  * 说    明：分母用 |Ref|，允许倒车；结果限幅到 ±9999%
  */
static int16_t RelErrPct(int16_t Ref, int16_t Est, uint8_t *Valid)
{
	int32_t Den;
	int32_t Err;

	if (Ref == 0)
	{
		if (Valid)	{*Valid = 0;}
		return 0;
	}

	if (Valid)	{*Valid = 1;}
	Den = (Ref < 0) ? -(int32_t)Ref : (int32_t)Ref;
	Err = ((int32_t)Est - (int32_t)Ref) * 100 / Den;

	if (Err >  9999)	{Err =  9999;}
	if (Err < -9999)	{Err = -9999;}
	return (int16_t)Err;
}

/**
  * 函    数：更新一路电阻滤波 + PLL观测
  * 参    数：res        电阻滤波器实例
  * 参    数：pll        PLL实例
  * 参    数：raw_mohm   新到的2ms原始R，mΩ
  * 参    数：seed_rpm   外部粗略转速（EMF+HF），rpm，仅用于未播种时给初值
  * 参    数：rpm        输出PLL估算转速（仅观测，不进入速度环）
  * 参    数：valid      输出幅值有效标志
  * 返 回 值：无
  * 说    明：R有效时先更新R_dc/R_ac，再让PLL吃R_ac。
  *           R无效时调用SpeedEstimator_Skip，只累计丢样/外推相位，不会立刻把
  *           转速清零；输出由PLL内部的f_out保持，连续500ms无有效幅值才归零。
  *           PLL输出不写SpdAct和CurRef，因此不会改变速度闭环。
  */
static void PllObs_UpdateChannel(ResistanceEstimator_t *res, SpeedEstimator_t *pll,
                                 int16_t raw_mohm, int16_t seed_rpm,
                                 volatile int16_t *rpm, volatile uint8_t *valid)
{
	float f;

	if (raw_mohm > 0 && ResistanceEstimator_Update(res, raw_mohm))
	{
		#if PLL_EMF_SEED_ENABLE
		if (!SpeedEstimator_IsSeeded(pll) && seed_rpm != 0)
		{
			int32_t sr = (seed_rpm > 0) ? (int32_t)seed_rpm : -(int32_t)seed_rpm;
			if (sr >= PLL_EMF_SEED_MIN_RPM)
			{
				SpeedEstimator_SeedRpm(pll, (float)sr);
			}
		}
		#endif
		SpeedEstimator_Update(pll, ResistanceEstimator_GetAc(res));
	}
	else
	{
		/*2ms窗无效只是少了一个样本，不能让PLL转速瞬间归零；只跳一拍并计时*/
		SpeedEstimator_Skip(pll);
	}

	/*输出取PLL内部保持的f_out：幅值短时不足或单拍丢样时保持上次有效转速；
	  只有连续SE_LOST_TIMEOUT_TICKS拍没有有效幅值/丢满样后GetOutputRpm才返回0*/
	*valid = SpeedEstimator_IsValid(pll);
	f = SpeedEstimator_GetOutputRpm(pll);
	if (!(f > 0.0f))	{f = 0.0f;}		//同时挡住负值和NaN
	if (f > 32767.0f)	{f = 32767.0f;}
	*rpm = (int16_t)(f + 0.5f);
}

/**
  * 函    数：进入指定菜单
  * 参    数：State 目标菜单
  * 返 回 值：无
  * 说    明：进入测量界面时把占空比归零、累加器清空，保证界面显示从0重新开始
  */
void Menu_Enter(uint8_t State)
{
	uint8_t PrevState = MenuState;

	MenuState = State;
	TestPWM = 0;
	CeSum = 0.0f;  CeCnt = 0;  CeLive = -1.0f;
	TeLive = -1;   IssLive = 0;  TeAvg = -1;

	RId_SetEnable(0);					//切菜单先撤掉500Hz注入，防止在别的模式里残留

	/*本工程速度环也开500Hz注入；离开速度/R测试界面时把测速状态清掉，
	  避免旧转速/旧滤波值带进下一次控制*/
	if (PrevState == MENU_R_TEST || PrevState == MENU_SPD_CTRL)
	{
		SpeedLoop_Init();
	}

	/*从别的界面切进速度环时也清一次，避免旧的SpdAct/SpdFilt把PI起点带偏*/
	if (State == MENU_SPD_CTRL && PrevState != MENU_SPD_CTRL)
	{
		SpeedLoop_Init();
	}

	if (State == MENU_CUR_CTRL || State == MENU_SPD_CTRL || State == MENU_R_TEST)
	{
		CurrentLoop_SetEnable(1);		//进入即接管电机，指令先给0（等价于零电流制动）
	}
	else
	{
		CurrentLoop_SetEnable(0);		//其余界面由主循环直接给占空比
	}

	/*速度界面：速度给定归零后由速度环接管电流指令；其余界面放手*/
	if (State == MENU_SPD_CTRL)
	{
		SpdRefL = 0;
		SpdRefR = 0;
		SpeedLoop_SetEnable(1);
	}
	else
	{
		SpeedLoop_SetEnable(0);
	}

	/*R Test：先复位电流环再开注入；速度控制：注入常开，R在线修正，
	  2ms同步平均把注入从EMF转速里扣掉。*/
	if (State == MENU_R_TEST)
	{
		CurrentLoop_Reset();
		RId_SetEnable(1);
	}
	else if (State == MENU_SPD_CTRL)
	{
		RId_SetEnable(1);
	}

	/*进入带注入的界面时，R滤波和PLL从当前冷态电阻/零相位重新开始。
	  PLL输出只做观测，不改变上面的速度环和电流指令。*/
	if (State == MENU_R_TEST || State == MENU_SPD_CTRL)
	{
		ResistanceEstimator_Reset(&ResL, EMF_RA_MOHM_L / 1000.0f);
		ResistanceEstimator_Reset(&ResR, EMF_RA_MOHM_R / 1000.0f);
		SpeedEstimator_Reset(&PllL);
		SpeedEstimator_Reset(&PllR);
		PllSpdL = 0;
		PllSpdR = 0;
		PllValidL = 0;
		PllValidR = 0;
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
	if (MenuState == MENU_R_TEST || MenuState == MENU_SPD_CTRL)
	{
		SpeedLoop_Init();				//退出带注入的界面时清掉测速状态
	}
	SpeedLoop_SetEnable(0);				//先撤速度环，否则它会在电流环关掉后继续写指令
	CurrentLoop_SetEnable(0);			//再关电流环（内部同时关注入），主循环才拿回电机控制权
	PllSpdL = 0;
	PllSpdR = 0;
	PllValidL = 0;
	PllValidR = 0;
	Motor_SetDuty(1, 0);				//电流环关掉后不会再刷新CCR，这里主动短路制动
	Motor_SetDuty(2, 0);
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
	CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);	//反电动势前馈系数，用Ce Test保存的Ce（唯一一次浮点）
	SpeedLoop_Init();		//速度环初始化：测速变量、两轮PI积分器清零
	ResistanceEstimator_Init(&ResL, EMF_RA_MOHM_L / 1000.0f);
	ResistanceEstimator_Init(&ResR, EMF_RA_MOHM_R / 1000.0f);
	SpeedEstimator_Init(&PllL);
	SpeedEstimator_Init(&PllR);
	PllSpdL = 0;  PllSpdR = 0;
	PllValidL = 0;  PllValidR = 0;
	Serial_Init();			//USART1（PA9/PA10）9600，示波帧走TXE中断，可收摇杆包
	CurAvg_Reset();			//滑动平均缓冲区用当前读数填满，避免上电后100ms内平均值偏小

	Timer_Init();			//定时器初始化，1ms定时中断一次（放在最后，保证前面模块都就绪）

	while (1)
	{
		OLED_Clear();				//先清显存，避免上一次的长字符串留下残影

		KeyNum = Key_GetNum();		//获取键码，松手瞬间返回一次

		/*---------------- 上位机改目标转速（两种格式都收） ----------------*/
		/*格式二（先查，精度高）：串口助手直接发数字，行尾\r\n
		  "100\r\n" 就是目标100rpm，分辨率1rpm、无死区、不乘9
		格式一（后查，兼容手机App）：[joystick,LH,LV,RH,RV]，LV是±100百分比
		两种都在收到的瞬间自动切进速度界面并使能速度环；
		注意这会打断正在进行的零点校准，校准期间别连上位机*/
		{
			int16_t CmdSpd;
			if (Serial_GetRpm(&CmdSpd))				//格式二：裸数字直接就是rpm
			{
				if (MenuState != MENU_SPD_CTRL)
				{
					Menu_Enter(MENU_SPD_CTRL);		//内部会把SpdRef清零并使能速度环
				}
				SpdRefL = CmdSpd;					//清零之后再写，顺序不能颠倒
				SpdRefR = CmdSpd;					//两轮同速前进/后退
			}
			if (Serial_GetJoystick(&CmdSpd))		//格式一：摇杆百分比
			{
				if (MenuState != MENU_SPD_CTRL)
				{
					Menu_Enter(MENU_SPD_CTRL);
				}
				SpdRefL = CmdSpd;
				SpdRefR = CmdSpd;
			}

			/*超时保护：SER_CMD_TIMEOUT_MS=0时Serial_CmdExpired()恒返回0，这段等于不存在
			  改成非0后，串口停止发指令超过该时间就把目标转速归零，防失控*/
			if (MenuState == MENU_SPD_CTRL && Serial_CmdExpired())
			{
				SpdRefL = 0;
				SpdRefR = 0;
			}
		}

		/*---------------- 按键处理：只处理当前菜单对应的按键 ----------------*/
		switch (MenuState)
		{
			case MENU_MAIN:
				if (KeyNum == 1)	//K1：进入高频注入测电阻
				{
					Menu_Enter(MENU_R_TEST);
				}
				else if (KeyNum == 2)	//K2：进入速度控制
				{
					Menu_Enter(MENU_SPD_CTRL);
				}
				else if (KeyNum == 3)	//K3：进入电流闭环控制
				{
					Menu_Enter(MENU_CUR_CTRL);
				}
				else if (KeyNum == 4)	//K4：进入电流零点校准
				{
					Menu_Enter(MENU_CAL);
				}
				break;
			case MENU_SPD_CTRL:
				/*K2/K3手动改速 = 退出上位机接管，之后串口指令的超时保护不再清零*/
				if (KeyNum == 2 || KeyNum == 3)	{Serial_CmdRelease();}
                if (KeyNum == 2)	//K2：速度指令加10
				{
					if (SpdRefL < MAX_SPEED_RPM && SpdRefR < MAX_SPEED_RPM) {SpdRefL += 10;SpdRefR += 10;}
					else {SpdRefL = MAX_SPEED_RPM;SpdRefR = MAX_SPEED_RPM;}
				}
				else if (KeyNum == 3)	//K3：速度指令减10
				{
					if (SpdRefL > -MAX_SPEED_RPM && SpdRefR > -MAX_SPEED_RPM) {SpdRefL -= 10;SpdRefR -= 10;}
					else {SpdRefL = -MAX_SPEED_RPM;SpdRefR = -MAX_SPEED_RPM;}
				}
				else if (KeyNum == 4)	//K4：退出
				{
					Menu_Quit();
				}
				break;

			case MENU_CUR_CTRL:
				if (KeyNum == 2)	//K2：电流指令加100mA（两轮同步，保持两轮一条指令）
				{
					if (CurRefL < CL_REF_MAX - CL_REF_STEP) {CurRefL += CL_REF_STEP;CurRefR += CL_REF_STEP;}
					else {CurRefL = CL_REF_MAX;CurRefR = CL_REF_MAX;}
				}
				else if (KeyNum == 3)	//K3：电流指令减100mA
				{
					if (CurRefL > -CL_REF_MAX + CL_REF_STEP) {CurRefL -= CL_REF_STEP;CurRefR -= CL_REF_STEP;}
					else {CurRefL = -CL_REF_MAX;CurRefR = -CL_REF_MAX;}
				}
				else if (KeyNum == 4)	//K4：退出
				{
					Menu_Quit();
				}
				break;

			case MENU_R_TEST:
				if (KeyNum == 4)		//K4：退出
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
		if (MenuState == MENU_CUR_CTRL || MenuState == MENU_SPD_CTRL)
		{
			PWML = 0;				//仅同步变量，不参与输出
			PWMR = 0;
		}
		else if (MenuState == MENU_TC)
		{
			PWML = 0;				//Te Test由测量流程直接写CCR，主循环不得再覆盖
			PWMR = 0;
		}

		/*---------------- 电磁时间常数测量：每轮约30ms，连续重复 ----------------*/
		/*思路：先短路制动让电流归零 -> 在同一个20kHz采样拍上施加阶跃并开始记录
		        -> 录满10ms（200点）后由TC_Analyze求63.2%上升时间 -> 立刻制动，进入下一轮
		  注意：这是堵转测量，测试期间必须把轮子按住，否则反电动势会把电流压下去*/
		/*---------------- 显示 ----------------*/
		if (MenuState == MENU_MAIN)
		{
			OLED_Printf(0, 0,  OLED_8X16, "02E R+PLL");
			OLED_Printf(0, 8,  OLED_6X8,  "9k6 40Hz T=%d", SerTxCnt);	//版本标记+发送计数：数字要一直涨
			OLED_Printf(0, 16, OLED_6X8,  "K1: R Estimate");
			OLED_Printf(0, 24, OLED_6X8,  "K2: Speed Ctrl");
			OLED_Printf(0, 32, OLED_6X8,  "K3: Current Ctrl");
			OLED_Printf(0, 40, OLED_6X8,  "K4: Current Cal");

			/*已保存的电机参数，-1表示还没测出*/
			if (TeSaved > 0) {OLED_Printf(0, 48, OLED_6X8, "Te=%4d us", TeSaved);}
			else             {OLED_Printf(0, 48, OLED_6X8, "Te=-1");}
			if (CeSaved > 0.0f) {OLED_Printf(0, 56, OLED_6X8, "Ce=%.6f", CeSaved);}
			else                {OLED_Printf(0, 56, OLED_6X8, "Ce=-1");}
		}
		else if (MenuState == MENU_SPD_CTRL)
		{
			/*同时显示编码器、EMF+高频注入测速、PLL观测和相对误差；
			  PLL转速只显示，不进入速度环；编码器为0时误差显示--*/
			int16_t ErrL, ErrR;
			uint8_t ValidL, ValidR;

			ErrL = RelErrPct(EncSpdL, SpdActL, &ValidL);
			ErrR = RelErrPct(EncSpdR, SpdActR, &ValidR);

			OLED_Printf(0,  0, OLED_6X8, "Speed Ctrl 02E");
			OLED_Printf(0,  8, OLED_6X8, "RefRPM :L%+05d R%+05d", SpdRefL, SpdRefR);
			OLED_Printf(0, 16, OLED_6X8, "EncRPM :L%+05d R%+05d", EncSpdL, EncSpdR);
			OLED_Printf(0, 24, OLED_6X8, "EMF+HF :L%+05d R%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 32, OLED_6X8, "PLLrpm :L%+05d R%+05d", PllSpdL, PllSpdR);

			if (ValidL && ValidR)
				{OLED_Printf(0, 48, OLED_6X8, "Err%   :L%+04d R%+04d", ErrL, ErrR);}
			else if (ValidL)	{OLED_Printf(0, 48, OLED_6X8, "Err%   :L%+04d R  --", ErrL);}
			else if (ValidR)	{OLED_Printf(0, 48, OLED_6X8, "Err%   :L  -- R%+04d", ErrR);}
			else				{OLED_Printf(0, 48, OLED_6X8, "Err%   :L  -- R  --");}

			OLED_Printf(0, 40, OLED_6X8, "R mOhm:L%4d R%4d", RIdL_mOhm, RIdR_mOhm);
			OLED_Printf(0, 56, OLED_6X8, "K2+10 K3-10 K4:Q");
		}
		else if (MenuState == MENU_CUR_CTRL)
		{
			/*CurRefL/R、CurAct单位mA，CurDuty是20kHz电流环本拍写入的CCR*/
			OLED_Printf(0,  0, OLED_6X8, "Current Ctrl");
			OLED_Printf(0, 24, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurRefL, CurRefR);
			OLED_Printf(0, 16, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurActL, CurActR);
			OLED_Printf(0, 24, OLED_6X8, "FF    :L%+05d R%+05d", CurFfL, CurFfR);
			OLED_Printf(0, 32, OLED_6X8, "CCR   :L%+05d R%+05d", CurDutyL, CurDutyR);
			OLED_Printf(0, 40, OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 48, OLED_6X8, "K2:+100 K3:-100");	
			OLED_Printf(0, 56, OLED_6X8, "K4:Quit");
		}
		else if (MenuState == MENU_R_TEST)
		{
			/*RIdL/RIdR单位mΩ；-1表示前20ms预热/尚未得到合法最小二乘结果*/
			OLED_Printf(0, 0,  OLED_6X8, "R Estimate");
			OLED_Printf(0, 8,  OLED_6X8, "500Hz +/-%d CCR", RID_INJ_CCR);
			if (RIdL_mOhm >= 0) {OLED_Printf(0, 16, OLED_6X8, "RL %4d mOhm", RIdL_mOhm);}
			else                {OLED_Printf(0, 16, OLED_6X8, "RL   WAIT");}
			if (RIdR_mOhm >= 0) {OLED_Printf(0, 24, OLED_6X8, "RR %4d mOhm", RIdR_mOhm);}
			else                {OLED_Printf(0, 24, OLED_6X8, "RR   WAIT");}
			OLED_Printf(0, 32, OLED_6X8, "IppL %4d mA", RIdIppL);
			OLED_Printf(0, 40, OLED_6X8, "IppR %4d mA", RIdIppR);
			OLED_Printf(0, 48, OLED_6X8, "N%4d ISR%3dus", (int)RIdCount, ISRTime);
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
		Serial_CmdTick();	//上位机指令保持计时，SER_CMD_TIMEOUT_MS=0时是空函数（无代码）

		/*反电动势测速每2ms更新，1ms一次的一阶平滑（τ=8ms）把它摊开，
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

		/*本工程的反电动势测速不再用1ms瞬时电流：
		  RId_BackgroundTask 每2ms用同步平均电压/电流 + 在线修正R更新 EmfSpd，
		  避免500Hz注入直接混进1ms采样。这里不再调用 GetSpeed_FromEMF。*/

		/*示波帧（蓝牙串口/串口）：六列
		    [plot, 左EMF+HF, 左相对误差%, 右EMF+HF, 右相对误差%, 左PLL, 右PLL]
		  速度单位输出轴 rpm，误差负/正表示 EMF 比编码器低/高；
		  编码器为0时误差列送0；PLL列只做低速观测，不参与速度闭环。*/
		SerDiv ++;
		if (SerDiv >= SER_PERIOD_MS)
		{
			int16_t ErrL, ErrR;
			uint8_t ValidL, ValidR;

			SerDiv = 0;
			ErrL = RelErrPct(EncSpdL, SpdActL, &ValidL);
			ErrR = RelErrPct(EncSpdR, SpdActR, &ValidR);
			if (Serial_SendScope(SpdActL, ValidL ? ErrL : 0,
			                     SpdActR, ValidR ? ErrR : 0,
			                     PllSpdL, PllSpdR))
			{
				SerTxCnt ++;		//返回1表示本帧真的开始发了
			}
		}

		/*编码器仍每50ms读一次，只更新显示；速度环每10ms一拍，反馈只用8ms平滑后的EMF*/
		EncDiv ++;
		if (EncDiv >= SL_ENC_TS_MS)
		{
			EncDiv = 0;
			EncL = Encoder_Get(1);			//左电机，TIM2
			EncR = Encoder_Get(2);			//右电机，TIM4

			/*编码器只更新显示/相对误差，不进入SpdAct和速度PI*/
			SpeedLoop_EncoderUpdate(EncL, EncR);
		}

		SpdDiv ++;
		if (SpdDiv >= SL_TS_MS)
		{
			SpdDiv = 0;
			/*速度环：SpdAct只取8ms平滑后的EMF，再做PI，输出直接写电流环目标；
			  不使能时只更新转速读数，不碰电流指令*/
			SpeedLoop_Update();
		}

		/*高频注入测电阻的40点最小二乘：20kHz中断只填双缓冲，这里每1ms取一块算；
		  算完同时用2ms平均值和修正R更新EmfSpd。RId未开启时本函数直接返回0。
		  同一个2ms新块再分给电阻滤波器：R_dc/R_ac 分离后，R_ac 送 PLL 观测。
		  PLL结果只写PllSpdL/R，不进入SpdAct、CurRef或速度PI。*/
		if (RId_BackgroundTask())
		{
			PllObs_UpdateChannel(&ResL, &PllL, RIdRawL_mOhm, SpdActL,
			                     &PllSpdL, &PllValidL);
			PllObs_UpdateChannel(&ResR, &PllR, RIdRawR_mOhm, SpdActR,
			                     &PllSpdR, &PllValidR);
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
