#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "PWM.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "LSM6DS3.h"
#include "ADC.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "ResistanceEstimator.h"
#include "SpeedEstimator.h"
#include "MyHFI.h"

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
/*电流环跑在DMA1通道1传输完成中断里，20kHz，与PWM同一节拍；02G 不使用编码器*/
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
#define GEAR_RATIO		9.27666f	//减速比
#define ROTOR_RAD_S_PER_RPM	0.104719755f	//2π/60，转子rpm换算为角速度rad/s
#define TORQUE_PER_CE	9.55f		//反电动势系数(V/转子rpm)换算为转矩常数N·m/A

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

uint8_t SpdDiv;						//速度环分频计数，10ms一拍
uint8_t PllDiv;						//PLL 环路分频计数，2ms一拍

/* 无感测速（HF+EMF、EMF+PLL、粗估/滤波、两段式切换）已封装到
   SpeedEstimator.c/.h；电阻/注入估计封装到 ResistanceEstimator.c/.h。
   本文件只保留 1ms/2ms/10ms 节拍调度、菜单和显示。 */

#define SER_PERIOD_MS	60			//当前四列数据帧约27ms，保留60ms节拍
uint8_t SerDiv;						//示波帧发送分频计数，1ms中断里累加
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

	ResistanceEstimator_SetEnable(0);	//切菜单先撤掉500Hz注入，防止在别的模式里残留

	/* 离开/进入速度界面时清掉无感测速的 PLL 相位、频率、模式和平滑值，
	   避免上一次速度页的状态带进下一次。注入和速度环节拍仍按 02D 保留。 */
	if (State == MENU_SPD_CTRL || PrevState == MENU_SPD_CTRL)
	{
		SpeedEstimator_Reset();
		HfiEnL = 1;
		HfiEnR = 1;
	}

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
		SpdCmdL = 0;
		SpdCmdR = 0;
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
		HfiEnL = 1;				//R Test 必须开注入才能估计 R
		HfiEnR = 1;
		ResistanceEstimator_SetEnable(1);
	}
	else if (State == MENU_SPD_CTRL)
	{
		ResistanceEstimator_SetEnable(1);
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
	Motor_SetDuty(1, 0);				//电流环关掉后不会再刷新CCR，这里主动短路制动
	Motor_SetDuty(2, 0);
	SpeedEstimator_Reset();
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

	ADC_CurrentInit();		//电流采样初始化，依赖TIM3的TRGO，必须在Motor_Init之后
	ResistanceEstimator_Init();		//高频注入测电阻/RId 状态初始化
	SpeedEstimator_Init();			//无感测速（HF+EMF/EMF+PLL）初始化，必须在开中断前
	CurrentLoop_Init();		//电流环初始化：给DMA1通道1开传输完成中断（20kHz），必须在ADC之后
	CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);	//反电动势前馈系数，用Ce Test保存的Ce（唯一一次浮点）
	SpeedLoop_Init();		//速度环初始化：测速变量、两轮PI积分器清零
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
		串口只写目标 SpdCmdL/R，实际给定 SpdRefL/R 由 SpeedLoop 每
		10ms 最多变化 1rpm（输出轴 100rpm/s）平滑靠近，不直接阶跃；
		注意这会打断正在进行的零点校准，校准期间别连上位机*/
		{
			int16_t CmdSpd;
			if (Serial_GetRpm(&CmdSpd))				//格式二：裸数字直接就是rpm
			{
				if (MenuState != MENU_SPD_CTRL)
				{
					Menu_Enter(MENU_SPD_CTRL);		//内部会把SpdRef/SpdCmd清零并使能速度环
				}
				SpdCmdL = CmdSpd;					//清零之后再写目标，顺序不能颠倒
				SpdCmdR = CmdSpd;					//两轮同速前进/后退
			}
			if (Serial_GetJoystick(&CmdSpd))		//格式一：摇杆百分比
			{
				if (MenuState != MENU_SPD_CTRL)
				{
					Menu_Enter(MENU_SPD_CTRL);
				}
				SpdCmdL = CmdSpd;
				SpdCmdR = CmdSpd;
			}

			/*超时保护：SER_CMD_TIMEOUT_MS=0时Serial_CmdExpired()恒返回0，这段等于不存在
			  改成非0后，串口停止发指令超过该时间就把目标转速归零，防失控*/
			if (MenuState == MENU_SPD_CTRL && Serial_CmdExpired())
			{
				SpdCmdL = 0;
				SpdCmdR = 0;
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
                if (KeyNum == 2)	//K2：速度指令目标加10
				{
					if (SpdCmdL < MAX_SPEED_RPM && SpdCmdR < MAX_SPEED_RPM) {SpdCmdL += 100;SpdCmdR += 100;}
					else {SpdCmdL = MAX_SPEED_RPM;SpdCmdR = MAX_SPEED_RPM;}
				}
				else if (KeyNum == 3)	//K3：速度指令目标减10
				{
					if (SpdCmdL > -MAX_SPEED_RPM && SpdCmdR > -MAX_SPEED_RPM) {SpdCmdL -= 100;SpdCmdR -= 100;}
					else {SpdCmdL = -MAX_SPEED_RPM;SpdCmdR = -MAX_SPEED_RPM;}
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
			OLED_Printf(0, 0,  OLED_8X16, "02G NO ENC");
			OLED_Printf(0, 8,  OLED_6X8,  "9k6 17Hz T=%d", SerTxCnt);	//版本标记+发送计数：数字要一直涨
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
			int16_t ActL, ActR, DutyL, DutyR, SpdL, SpdR;
			float OmegaL, OmegaR, PinL, PinR, PoutL, PoutR;

			/*输入功率（每轮）：P_in = 12.6V × (CCR/3600) × (实际电流/mA换算成A)
			  输出功率（每轮）：P_out = 转子角速度(rad/s) × 9.55 × Ce(V/转子rpm) × 实际电流(A)
			  左右轮分别计算、分别显示；CeSaved 是主界面保存的反电动势系数，
			  电流用20kHz实际采样值。*/
			ActL = CurActL;
			ActR = CurActR;
			DutyL = CurDutyL;
			DutyR = CurDutyR;
			SpdL = SenSpdL;
			SpdR = SenSpdR;

			PinL = VBAT_V * ((float)DutyL / (float)PWM_ARR) * ((float)ActL / 1000.0f);
			PinR = VBAT_V * ((float)DutyR / (float)PWM_ARR) * ((float)ActR / 1000.0f);

			OmegaL = (float)SpdL * GEAR_RATIO * ROTOR_RAD_S_PER_RPM;
			OmegaR = (float)SpdR * GEAR_RATIO * ROTOR_RAD_S_PER_RPM;
			PoutL = OmegaL * TORQUE_PER_CE * CeSaved * ((float)ActL / 1000.0f);
			PoutR = OmegaR * TORQUE_PER_CE * CeSaved * ((float)ActR / 1000.0f);

			/*02G 完全无编码器：速度环反馈直接使用两段式 SenSpd，
			  ActRPM 就是速度环实际反馈；Mode 的 H/P 分别表示
			  HF+EMF / EMF+PLL。*/
			OLED_Printf(0,  0, OLED_6X8, "Speed Ctrl 02G");
			OLED_Printf(0,  8, OLED_6X8, "RefRPM :L%+05d R%+05d", SpdRefL, SpdRefR);
			OLED_Printf(0, 16, OLED_6X8, "ActRPM :L%+05d R%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 24, OLED_6X8, "Pin  L%+06.2f R%+06.2fW", PinL, PinR);
			OLED_Printf(0, 32, OLED_6X8, "Pout L%+06.2f R%+06.2fW", PoutL, PoutR);
			OLED_Printf(0, 40, OLED_6X8, "SenRPM :L%+05d R%+05d", SenSpdL, SenSpdR);
			OLED_Printf(0, 48, OLED_6X8, "Mode   :L %c R %c",
			            SenModeL ? 'P' : 'H', SenModeR ? 'P' : 'H');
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
			OLED_Printf(0, 8,  OLED_6X8, "500Hz +/-%d CCR", HFI_INJ_CCR);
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

		/*HF+EMF 低速测速每2ms更新，1ms一次一阶平滑把它摊开；
		  平滑后的 SpdFilt 也供 20kHz 电流环反电动势前馈读取。*/
		SpeedEstimator_Tick1ms();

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
		  ResistanceEstimator 每2ms给出同步平均 U/I 和在线 R，
		  SpeedEstimator_UpdateEmfWindow 再用它更新 HF+EMF 和 PLL 粗估。*/

		/*示波帧（蓝牙串口/串口）：当前实际发送
		    [plot, 左Ref, 左Sen, 右Sen, 左CurAct, 右CurAct]；
		   Ref 为速度环实际使用的平滑后目标，Sen 为两段式选中的无感转速，
		   速度单位输出轴 rpm，CurAct 为 20kHz 实际电流、单位 mA。*/
		SerDiv ++;
		if (SerDiv >= SER_PERIOD_MS)
		{
			SerDiv = 0;
			if (Serial_SendScope(SpdRefL, SenSpdL, SenSpdR, CurActL, CurActR))
			{
				SerTxCnt ++;		//返回1表示本帧真的开始发了
			}
		}

		SpdDiv ++;
		if (SpdDiv >= SL_TS_MS)
		{
			SpdDiv = 0;
			/*先更新 HfEmfSpd、两段式模式和 SenSpd，再让速度环用新反馈做 PI。*/
			SpeedEstimator_Update10ms();
			SpeedLoop_Update();
		}

		/* 无感 PLL 每 2ms 更新一次：Macro-R 粗估播种、环路 PI 由
		   MyPLL 完成，PllSpd 换算在 SpeedEstimator_PllUpdate() 里完成。
		   速度环反馈只读 SpdAct（=SenSpd），PLL 不直接写 SpdAct/CurRef。 */
		PllDiv ++;
		if (PllDiv >= 2)
		{
			PllDiv = 0;
			if (MenuState == MENU_SPD_CTRL)
			{
				SpeedEstimator_PllUpdate();
			}
		}

		/*高频注入测电阻：20kHz中断只填双缓冲，这里每1ms检查并处理满窗；
		  处理完新2ms窗后，用该窗平均 U/I 和在线 R 更新两轮无感测速。*/
		if (ResistanceEstimator_BackgroundTask())
		{
			SpeedEstimator_UpdateEmfWindow(RIdMeanUL_mV, RIdMeanIL_mA, RIdL_mOhm,
			                                RIdMeanUR_mV, RIdMeanIR_mA, RIdR_mOhm);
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
