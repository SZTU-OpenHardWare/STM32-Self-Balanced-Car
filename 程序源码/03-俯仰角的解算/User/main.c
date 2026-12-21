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
#include "Attitude.h"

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

/*分级菜单：主界面、电磁时间常数测量、反电动势系数测量、电流零点校准、电流闭环*/
/*按键引脚：K1-PB10，K2-PB11，K3-PA5，K4-PA4*/
/*IMU引脚：CS-PA15，SCK-PB3，MISO-PB4，MOSI-PB5，INT1-PB0，SCx-PB1*/
/*电流采样：PA2-左电机，PA3-右电机，由TIM3_TRGO在PWM周期中点触发，DMA搬运*/
/*菜单结构：K1进入Te Test（堵转测电磁时间常数），K2进入Ce Test（测反电动势系数）*/
/*          K3进入Current Ctrl（电流闭环，两轮同步给一条指令），K4进入电流零点校准*/
/*          （K2原为Speed Ctrl：速度环串电流环，速度环输出即两轮各自的电流目标）*/
/*电流环跑在DMA1通道1传输完成中断里，20kHz，与PWM同一节拍；编码器同在1kHz中断里，50ms读一次*/
/*Te/Ce测试界面用K2、K3加减左轮占空比，K4保存并返回主界面；测试期间右轮始终保持短路制动*/
/*本次不显示IMU数据，但ISR仍按1kHz读取，姿态数据保留在AccRaw/GyroRaw中供后续使用*/
/*DS:Ce=Ea/(n*减速比)，Ea=Ua-Ia*Ra，Ra取额定2.15Ω；n为输出轴rpm，乘减速比换成转子rpm*/
/*    Te:一阶系统i(t)=Iss*(1-e^(-t/τ))，电流升到稳态63.2%所用的时间就是τ=L/R*/

/*==============================================================================
  本项目：03-俯仰角的解算（在 02-速度电流双闭环 基础上增量开发）

  目标：把"1-平衡车程序框架"里的俯仰角解算逻辑搬到本板（LSM6DS3 + 软件SPI），
        单独做出可观测、可标定的姿态模块，**暂不接入直立环**。

  已实现：
      · Hardware/Attitude.c —— 加速度计 atan2 + 陀螺单拍增量 + 自适应互补滤波
      · Hardware/MyMath.c   —— 整数 CORDIC atan2（从参考工程整份复制）
      · 1kHz 解算（跟 TIM1 中断同节拍），SPI 突发读 12 字节约 11.6us
      · 零偏标定：K1 一键标定，1 秒 1000 点平均，标定后当前姿态即 0°
      · OLED 姿态页：融合角 / 加速度计角 / 陀螺角 / 原始角速度 / 三路零偏
      · 串口姿态帧：姿态页时把示波帧的三列换成角度（0.1° 单位）

  未接入（本项目范围之外）：
      · 直立环 PID（BalancePID）与电机输出 —— 姿态页与主界面均保持短路制动
      · 电流环/速度环保持原样可用，但与本项目无关，不动其参数

  角度约定：-32768~32767 ↔ -180~+180°，1 LSB = 360/65536 = 0.0054932°
            显示与串口统一用 0.1° 整数（Att_ToDeg10）
==============================================================================*/

/*---------------- 菜单状态 ----------------*/
#define MENU_MAIN	0			//上电初始界面
#define MENU_TC		1			//电磁时间常数测量，堵转，20kHz阶跃响应
#define MENU_SPD_CTRL		2	//速度电流双闭环
#define MENU_CAL	3			//电流零点校准
#define MENU_CUR_CTRL		4			//电流闭环控制，两轮共用一条指令
#define MENU_ATT			5			//俯仰角解算：三路角度观测 + 零偏标定，不驱动电机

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

volatile int16_t EncL, EncR;			//编码器50ms增量，左TIM2、右TIM4
uint8_t EncDiv;						//编码器读取分频计数，50ms取一次
#define SER_PERIOD_MS	25			//示波帧发送节拍，25ms=40Hz；9600下一帧21字节占21.88ms，占87.5%，余量3.1ms
uint8_t SerDiv;						//示波帧发送分频计数，1ms中断里累加，满25ms发一次
volatile uint16_t SerTxCnt;			//示波帧启动成功的累计次数，主界面显示，用来判断中断里到底有没有在发
uint8_t IMUOK;
uint8_t AttRawView = 1;						//姿态页显示模式：0=角度页，1=原始三轴页，K2切换
											//当前处于轴/量程核对阶段，默认进原始值页；核对完改回 0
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
  * 函    数：在OLED指定行显示一个定点角度
  * 参    数：Y      行坐标（0/8/16/.../56）
  * 参    数：Label  定宽标签，建议6字符，如 "Pitch "
  * 参    数：Angle16 16位定点角度（-32768~32767 ↔ -180~180°）
  * 返 回 值：无
  * 说    明：显示到 0.1°，带正负号；先取绝对值再拆整数/小数位，
  *           避免 C 的负数取模得到 "-0.5" 被印成 "0.5"
  */
static void Att_ShowAngle(uint8_t Y, char *Label, int16_t Angle16)
{
	int16_t Deg10 = Att_ToDeg10(Angle16);
	char Sign = (Deg10 < 0) ? '-' : '+';
	int16_t Mag = (Deg10 < 0) ? (int16_t)(-Deg10) : Deg10;

	OLED_Printf(0, Y, OLED_6X8, "%s%c%02d.%01d", Label, Sign, Mag / 10, Mag % 10);
}

/**
  * 函    数：进入指定菜单
  * 参    数：State 目标菜单
  * 返 回 值：无
  * 说    明：进入测量界面时把占空比归零、累加器清空，保证界面显示从0重新开始
  */
void Menu_Enter(uint8_t State)
{
	MenuState = State;
	TestPWM = 0;
	CeSum = 0.0f;  CeCnt = 0;  CeLive = -1.0f;
	TeLive = -1;   IssLive = 0;  TeAvg = -1;

	if (State == MENU_CUR_CTRL || State==MENU_SPD_CTRL)
	{
		CurrentLoop_SetEnable(1);		//进入即接管电机，指令先给0（等价于零电流制动）
	}
	else
	{
		CurrentLoop_SetEnable(0);		//其余界面由主循环直接给占空比

		/*短路制动：电流环关闭后不再写 CCR，若不清零，电机就会保持上一页
		  最后的占空比继续转。姿态页绝不允许带转，主界面/校准页同理*/
		Motor_SetDuty(1, 0);
		Motor_SetDuty(2, 0);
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
}

/**
  * 函    数：返回主界面
  * 参    数：无
  * 返 回 值：无
  * 说    明：占空比归零即短路制动，PWML在下一轮主循环被刷成0
  */
void Menu_Quit(void)
{
	SpeedLoop_SetEnable(0);				//先撤速度环，否则它会在电流环关掉后继续写指令
	CurrentLoop_SetEnable(0);			//再关电流环，主循环才拿回电机控制权
	TestPWM = 0;

	/*关电流环只是停止写 CCR，硬件仍保持上一次的值，必须显式清零才是短路制动*/
	Motor_SetDuty(1, 0);
	Motor_SetDuty(2, 0);

	Att_CalibFlag = 0;					//中止未完成的姿态零偏标定，下次进来重新开始

	MenuState = MENU_MAIN;
}

int main(void)
{
	/*模块初始化*/
	OLED_Init();			//OLED初始化
	Key_Init();				//非阻塞式按键初始化

	IMUOK = LSM6DS3_Init();	//LSM6DS3初始化，返回1表示ID校验通过
	Att_Init();				//姿态解算初始化：清零偏/清融合累加器，必须在TIM1使能之前

	Motor_Init();			//电机初始化，内含PWM_Init，TIM3跑20kHz并输出ADC触发用的TRGO
	                        //上电即处于短路制动态
	Encoder_Init();			//编码器初始化：左TIM2(PA0/PA1)、右TIM4(PB6/PB7)

	ADC_CurrentInit();		//电流采样初始化，依赖TIM3的TRGO，必须在Motor_Init之后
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
				if (KeyNum == 1)	//K1：进入俯仰角解算界面
				{
					Menu_Enter(MENU_ATT);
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

			case MENU_ATT:
				if (KeyNum == 1)		//K1：零偏标定，按下后车体保持静止约1秒
				{
					Att_StartCalib();
				}
				else if (KeyNum == 2)	//K2：角度页 / 原始三轴页 切换
				{
					AttRawView = !AttRawView;
				}
				else if (KeyNum == 4)	//K4：返回主界面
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
			OLED_Printf(0, 0,  OLED_8X16, "Balance Car v1.0");
			OLED_Printf(0, 16, OLED_6X8,  "9k6 40Hz T=%d", SerTxCnt);	//版本标记+发送计数：数字要一直涨
			OLED_Printf(0, 24, OLED_6X8,  "K1: Attitude");
			OLED_Printf(0, 32, OLED_6X8,  "K2:Speed K3:Cur");
			OLED_Printf(0, 40, OLED_6X8,  "K4: Current Cal");

			/*已保存的电机参数，-1表示还没测出*/
			if (TeSaved > 0) {OLED_Printf(0, 48, OLED_6X8, "Te=%4d us", TeSaved);}
			else             {OLED_Printf(0, 48, OLED_6X8, "Te=-1");}
			if (CeSaved > 0.0f) {OLED_Printf(0, 56, OLED_6X8, "Ce=%.6f", CeSaved);}
			else                {OLED_Printf(0, 56, OLED_6X8, "Ce=-1");}
		}
		else if (MenuState == MENU_SPD_CTRL)
		{
			/*Ref/Act单位rpm，Cur是速度环本拍写下的电流环目标，mA*/
			OLED_Printf(0,  0, OLED_6X8, "Speed Ctrl");
			OLED_Printf(0,  8, OLED_6X8, "RefRPM :L%+05d R%+05d", SpdRefL, SpdRefR);
			OLED_Printf(0, 16, OLED_6X8, "ActRPM :L%+05d R%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 24, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurRefL, CurRefR);
			OLED_Printf(0, 32, OLED_6X8, "L%5.2fV R%5.2fV", CurDutyL/3600.0f*12.6f, CurDutyR/3600.0f*12.6f);
			OLED_Printf(0, 40, OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 48, OLED_6X8, "K2:+50 K3:-50");
			OLED_Printf(0, 56, OLED_6X8, "K4:Quit");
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
		else if (MenuState == MENU_ATT)
		{
			/*先取一份快照：1kHz中断在后台改这三个轴，逐行读可能出现同一屏内
			  三行来自不同采样拍。对"看哪个轴在感受重力"这个用途，快照已足够*/
			int16_t AX = AccRaw[0], AY = AccRaw[1], AZ = AccRaw[2];
			int16_t GX = GyroRaw[0], GY = GyroRaw[1], GZ = GyroRaw[2];

			if (!IMUOK)
			{
				/*ID 不对时把读到的值打出来：00=SPI没通  FF=片选/接线问题  69=正常*/
				OLED_Printf(0, 0,  OLED_6X8, "Attitude 1kHz");
				OLED_Printf(0, 16, OLED_6X8, "IMU NOT FOUND");
				OLED_Printf(0, 24, OLED_6X8, "WHO_AM_I=%02X", LSM6DS3_WhoAmI);
			}
			else if (AttRawView)
			{
				/*原始三轴页：加速度单位 0.061mg（静止1g≈16393），陀螺 8.75mdps
				  判读方法：
				    · 直立静止时哪个轴≈+16393 → 那个轴就是竖直轴（Z 轴竖直向上时 AZ≈+16393）
				    · 前后倾斜时哪个轴在变     → 那个轴就是前向轴（应取它做 atan2 的 y）
				    · 绕横轴转动时哪个陀螺在变 → 那个轴就是俯仰角速度轴
				  符号判据：前倾时前向轴应为负、陀螺轴为正，两者同号才能直接互补融合*/
				OLED_Printf(0, 0,  OLED_6X8, "RAW XYZ  1kHz");
				OLED_Printf(0, 8,  OLED_6X8, "AX%+06d AY%+06d", AX, AY);
				OLED_Printf(0, 16, OLED_6X8, "AZ%+06d", AZ);
				OLED_Printf(0, 24, OLED_6X8, "GX%+06d GY%+06d", GX, GY);
				OLED_Printf(0, 32, OLED_6X8, "GZ%+06d", GZ);

				/*融合角同屏，便于把原始值和角度对照起来看*/
				Att_ShowAngle(40, "Pitch ", Att_Pitch16);

				/*两个加速度零偏：若直立校准过，[1] 应接近 0；
				  若 [1] 是个上万的大负数，说明校准姿态下竖直轴并不等于 1g*/
				OLED_Printf(0, 48, OLED_6X8, "OfsA %+05d%+05d", Att_Offset[0], Att_Offset[1]);
			}
			else
			{
				/*角度页：三路角度同屏对照，方便判断哪一路不对
				  Pitch = 融合输出；Acc = 加速度计单次；Gyro = 陀螺单拍增量积分
				  正常现象：静止时三路应基本重合，晃动时 Acc 抖、Gyro 平滑、Pitch 跟 Gyro*/
				OLED_Printf(0, 0, OLED_6X8, "Attitude 1kHz");

				Att_ShowAngle(8,  "Pitch ", Att_Pitch16);
				Att_ShowAngle(16, "Acc   ", Att_Acc16);
				Att_ShowAngle(24, "Gyro  ", Att_Gyro16);

				/*原始角速度，单位LSB（1LSB=8.75mdps）。看它是否为0，可判断零偏标定是否有效*/
				OLED_Printf(0, 32, OLED_6X8, "Graw  %+06d", Att_GyroRaw);

				/*三路零偏：前向加速度、竖直加速度、陀螺。竖直轴的理想值是1g=16393，
				  但这里存的是"实测减1g"，所以接近0才正常*/
				OLED_Printf(0, 40, OLED_6X8, "Ofs %+05d%+05d", Att_Offset[0], Att_Offset[1]);
				OLED_Printf(0, 48, OLED_6X8, "OfsG  %+05d", Att_Offset[2]);
			}

			if (Att_CalibFlag)
			{
				OLED_Printf(0, 56, OLED_6X8, "CAL %4d/1000", Att_CalibCnt);
			}
			else if (AttRawView)
			{
				OLED_Printf(0, 56, OLED_6X8, "K1:CAL K2:Ang");
			}
			else
			{
				OLED_Printf(0, 56, OLED_6X8, "K1:CAL K2:Raw");
			}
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

		/*转速平滑：50ms的实测转速是阶梯量，1ms一次的一阶平滑把它摊开，
		  供20kHz电流环算反电动势前馈（时间常数8ms，远快于速度环）*/
		SpeedLoop_FilterTick();

		if (IMUOK)			//IMU初始化成功才读取，避免对空总线发SPI
		{
			/*1kHz读一次IMU，一次突发读12字节，9MHz下约11.6us*/
			LSM6DS3_ReadAxes(AccRaw, GyroRaw);

			/*姿态解算：减零偏 → 加速度计 atan2 → 陀螺单拍增量 → 自适应互补滤波
			  纯整数约8~10us，与SPI合计约20us，1ms预算内余量充足
			  放在1kHz而不是参考工程的200Hz，是为了让后续直立环直接拿到新鲜角度*/
			Att_Update(AccRaw, GyroRaw);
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

		/*示波帧：照参考工程的 [plot,...] 三列，25ms一拍（40Hz），等间隔采样
		  只发左轮，三列int16定点数：目标转速,实际转速,电流指令；帧尾带\r\n，
		  由TXE中断逐字节发送，本函数只拼帧、不阻塞*/
		SerDiv ++;
		if (SerDiv >= SER_PERIOD_MS)
		{
			SerDiv = 0;

			if (MenuState == MENU_ATT)
			{
				/*姿态页：借用同一个三列定宽帧，三列换成角度（0.1°单位）
				  接收端仍按 ']' 分帧，列序为 融合角 / 加速度计角 / 陀螺角
				  例 [plot,0123,0121,0125] 即 12.3° / 12.1° / 12.5°
				  这样上位机不用改协议，切换页面就能看姿态波形*/
				if (Serial_SendScope(Att_ToDeg10(Att_Pitch16),
				                     Att_ToDeg10(Att_Acc16),
				                     Att_ToDeg10(Att_Gyro16)))	{SerTxCnt ++;}
			}
			else
			{
				if (Serial_SendScope(SpdRefL, SpdActL, CurRefL))	{SerTxCnt ++;}	//返回1表示本帧真的开始发了
			}
		}

		/*编码器：每50ms取一次增量，50ms/次足够测速，1kHz里不必每拍都读*/
		EncDiv ++;
		if (EncDiv >= 50)
		{
			EncDiv = 0;
			EncL = Encoder_Get(1);			//左电机，TIM2
			EncR = Encoder_Get(2);			//右电机，TIM4

			/*速度环：测速后做PI，输出直接写电流环目标；不使能时只测速*/
			SpeedLoop_Update(EncL, EncR);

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
