#include "stm32f10x.h"                  // Device header
#include <stdio.h>                      // printf：已在 Serial.c 重定向到 USART1
#include <string.h>                     // strcmp/strcpy：滑块名称映射用
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "LSM6DS3.h"
#include "ADC.h"
#include "CurrentLoop.h"
#include "ResistanceEstimator.h"
#include "SpeedLoop.h"
#include "SpeedEstimator.h"
#include "Attitude.h"
#include "Balance.h"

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

/*分级菜单：主界面、直立平衡、姿态解算、速度控制、电流闭环、电流零点校准*/
/*按键引脚：K1-PB10，K2-PB11，K3-PA5，K4-PA4*/
/*IMU引脚：CS-PA15，SCK-PB3，MISO-PB4，MOSI-PB5，INT1-PB0，SCx-PB1*/
/*电流采样：PA2-左电机，PA3-右电机，由TIM3_TRGO在PWM周期中点触发，DMA搬运*/
/*菜单结构：主界面 K1进入Balance、K2进入Attitude、K3进入Speed Ctrl、K4进入Current Cal*/
/*          Balance内 K1启停、K2/K3调速；Speed Ctrl内 K1进Current Ctrl*/
/*电流环跑在DMA1通道1传输完成中断里，20kHz，与PWM同一节拍；TIM1中断跑1kHz（1ms）*/
/*Te/Ce测试界面用K2、K3加减左轮占空比，K4保存并返回主界面；测试期间右轮始终保持短路制动*/
/*IMU按1kHz读取，每次突发读12字节约70us；六轴各做时间常数2ms的一阶低通后再交给姿态解算*/
/*DS:Ce=Ea/(n*减速比)，Ea=Ua-Ia*Ra，Ra取额定2.15Ω；n为输出轴rpm，乘减速比换成转子rpm*/
/*    Te:一阶系统i(t)=Iss*(1-e^(-t/τ))，电流升到稳态63.2%所用的时间就是τ=L/R*/

/*==============================================================================
  07G-完全无编码器平衡车

  基础：07F-无感测速+高频注入修正电阻 的完整平衡车；
  测速：改用 02G-完全无编码器测速 的测速程序架构。

  保留 07F 的控制环与外设：
      · 电流环 20kHz；
      · 位置环/速度环 50ms，角度环/角速度环/转向环 1ms；
      · IMU 1kHz 采样+2ms 低通、1kHz 姿态解算；
      · 菜单、OLED、串口、蓝牙调参、倒地保护和短路制动。

  替换为 02G 的测速链：
      · 20kHz：MyEMFCalculator 做瞬时 EMF（RC 逆滤波、R/L 补偿、4 点平均）
        → MyPLL_Sample()；同时 ResistanceEstimator_Sample() 填 2ms 窗口；
      · 1ms：ResistanceEstimator_BackgroundTask() 处理；SpeedEstimator 左右轮
        交替，每拍只更新单侧轮的 EmfSpd、PLL 粗估和 PLL 环（单轮仍 2ms），
        并用 SpeedEstimator_Tick1ms() 平滑 HF+EMF 低速输出；
      · 10ms：SpeedEstimator_Update10ms() 做 HF+EMF / EMF+PLL 两段式切换，
              输出 SenSpd、SenMode 和按轮 HfiEn；
      · 50ms：SpeedLoop_UpdateRamp() 对速度指令做非对称限速（加速100rpm/s、
              减速不限），SpeedLoop_Update() 先令 SpdAct = SenSpd，再做 50ms 速度 PI；
              Balance 的 50ms 速度/位置环同样使用这个 SpdAct。

  测速相关模块：
      MyEMFCalculator.c/.h   20kHz 瞬时 EMF、4 点平均、2ms 平均 EMF 转速
      MyPLL.c/.h             5kHz 正交 PLL、EMF 高通/低通、粗估保护
      MyHFI.c/.h             500Hz ±360CCR 方波，按轮使能
      ResistanceEstimator.c/.h  40 点 RL 最小二乘、在线 R、2ms 平均 U/I
      SpeedEstimator.c/.h    HF+EMF、EMF+PLL、10ms 两段式切换

  与 02G 的区别：02G 的 10ms 速度环、100rpm/s 给定斜坡和 OLED 功率显示
  没有搬入；本工程继续保持 07F 的 50ms 速度环和 5000/600 整定。
  速度上限仍为 07F 的 MAX_SPEED_RPM=450，两段式阈值为 HF+EMF >220rpm 进 PLL、
  PLL <200rpm 回 HF+EMF。PLL 模式下对应轮的 HfiEn=0，HF+EMF 轮保留注入。

  角度约定：-32768~32767 ↔ -180~+180°，1 LSB = 360/65536 = 0.0054932°
            显示与串口统一用 0.1° 整数（Att_ToDeg10）
  偏航约定：内部 0.1°/s 整数（deg10/s），右转为正；OLED 显示成 °/s 一位小数
==============================================================================*/

/*---------------- 菜单状态 ----------------*/
#define MENU_MAIN	0			//上电初始界面
#define MENU_TC		1			//电磁时间常数测量，堵转，20kHz阶跃响应
#define MENU_SPD_CTRL		2	//速度电流双闭环
#define MENU_CAL	3			//电流零点校准
#define MENU_CUR_CTRL		4			//电流闭环控制，两轮共用一条指令
#define MENU_ATT			5			//俯仰角解算：三路角度观测 + 零偏标定，不驱动电机
#define MENU_BAL			6			//直立环 + 速度环串级，驱动电机

/*---------------- 测量用常量 ----------------*/
#define VBAT_V			12.6f		//供电电压，按占空比折算电枢平均电压
#define GEAR_RATIO		9.27666f	//减速比（仅反电动势换算/测试用）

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

uint8_t SlowDiv;						//50ms慢任务分频
uint8_t SpdDiv;							//10ms两段式无感切换分频
#define SER_PERIOD_MS	25			//示波帧发送节拍，25ms=40Hz；9600下一帧21字节占21.88ms，占87.5%，余量3.1ms
uint8_t SerDiv;						//示波帧发送计时，1ms中断里按1累加，满25ms发一次
volatile uint8_t SerDue;			//到25ms发帧时刻（主循环取走）
uint8_t IMUOK;
uint8_t AttCalStep = 0;						//姿态页校准进度：0=下一次按K1校陀螺，1=下一次按K1校加速度计
uint8_t AttRawView = 1;						//姿态页显示模式：0=角度页，1=原始三轴页，K2切换
											//当前处于轴/量程核对阶段，默认进原始值页；核对完改回 0
volatile int16_t AccRaw[3], GyroRaw[3];		//ISR写入、主循环读取，必须加volatile

/*==============================================================================
  四环的输入/输出变量与 PID 状态，全部在本文件定义，模块里不再藏静态实例。
  每个环的更新函数只吃形参、吐返回值，模块之间不通过全局量耦合。
==============================================================================*/
/*---- 电流环（20kHz，DMA 中断里跑）----*/
volatile int16_t CurRefL, CurRefR;			//电流指令，mA（角速度环写）
volatile int16_t CurActL, CurActR;			//本拍实测电流，mA
volatile int16_t CurDutyL, CurDutyR;		//本拍输出，CCR
volatile int16_t CurFfL, CurFfR;			//反电动势前馈，CCR
MyPID_t PidCurL, PidCurR;				//两轮电流环 PID 状态（CurrentLoop 中断里要用，不能 static）

/*---- 角度环 P（1ms，TIM1 中断里跑）：θref - θ --> ωref ----*/
volatile int16_t BalTheta;					//实测融合角，角度LSB（前倾为正，已扣机械中值）
volatile int16_t BalThetaRef;				//目标俯仰角，角度LSB（速度环出、低通+限幅后）
volatile int16_t BalRateRef;				//目标角速度，陀螺LSB（角度环输出）
static MyPID_t PidAng;						//角度环 P 参数（数值在 main 里 MyPID_Init 填）
/*---- 角速度环 PI（1ms，TIM1 中断里跑）：ωref - ω --> 电流指令 ----*/
volatile int16_t BalCurCmd;					//电流指令，mA（角速度环输出，直立环的最终输出）
static MyPID_t PidRate;						//角速度环 PI 参数

/*---- 速度环（50ms，TIM1 中断里跑）----*/
static MyPID_t PidSpd;						//速度环 PI 状态
static int16_t SpdCmdRaw;					//速度环原始输出，角度LSB，50ms刷新
static int32_t SpdCmdQ4;					//倾角指令低通累加器，Q4，1ms刷新

/*---- 位置环 PD（50ms，TIM1 中断里跑）：位置误差(mm) --> 倾角指令 ----*/
volatile int32_t PosErr_um;					//位置误差累加器，µm（1LSB=1µm，正=落后于目标）
static MyPID_t PidPos;						//位置环 PD 状态
static int16_t PosCmdRaw;					//位置环输出，角度LSB，50ms刷新

/*---- 转向环（偏航角速度环，1ms，TIM1 中断里跑）：目标/实测偏航角速度 --> 差动电流 ----*/
volatile int16_t BalYawRef;					//目标偏航角速度，0.1°/s（右摇杆，右转为正）
volatile int16_t BalYawAct;					//实测偏航角速度，0.1°/s（GZ 换算，右转为正）
volatile int16_t BalYawCmd;					//差动电流，mA（转向环输出，加左轮减右轮）
static MyPID_t PidYaw;						//转向环 PI 参数
volatile uint16_t ISRTime;					//ISR退出时的TIM1计数值，即ISR占用时间（us）
volatile uint8_t ISRError;					//最近500ms内是否有ISR执行超过1ms
volatile uint16_t ISRErrorHold;				//ISRError保持计数，1ms递减，到0清标志
volatile uint16_t MainLoopCnt;				//主循环心跳计数，OLED上显示用于确认主循环是否还在跑
volatile uint16_t CurSampleBuf_L[100],CurSampleBuf_R[100];
volatile uint8_t CurSampleIdx;
volatile float CurAvg_L, CurAvg_R;				//100点(1ms×100=100ms)滑动平均后的电流值，单位A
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
  * 函    数：在OLED指定位置显示一个偏航角速度
  * 参    数：X      列坐标（像素，6x8字体每字符6px）
  * 参    数：Y      行坐标（0/8/16/.../56）
  * 参    数：Yaw10  偏航角速度，单位0.1°/s
  * 返 回 值：无
  * 说    明：输出 "+012.0" 这种 6 字符定宽格式，单位 °/s 由调用方补。
  *           先取绝对值再拆整数/小数位，避免 -0.5 被印成 "0.5"。
  */
static void Yaw_ShowDps(uint8_t X, uint8_t Y, int16_t Yaw10)
{
	char Sign = (Yaw10 < 0) ? '-' : '+';
	int16_t Mag = (Yaw10 < 0) ? (int16_t)(-Yaw10) : Yaw10;

	OLED_Printf(X, Y, OLED_6X8, "%c%03d.%01d", Sign, Mag / 10, Mag % 10);
}

/**
  * 函    数：进入指定菜单
  * 参    数：State 目标菜单
  * 返 回 值：无
  * 说    明：进入测量界面时把占空比归零、累加器清空，保证界面显示从0重新开始
  */
/*退出/进入直立页、停止、倒地保护时，把速度环/位置环输出和角度指令滤波
  一起清掉。只清 BalEn 不够：SpdCmdRaw/PosCmdRaw/SpdCmdQ4 是上一轮遗留的
  静态量，重新进页面时 OLED 会显示旧 Cmd/P，重新使能时旧值还会先喂给
  PitchRef_Filter 和角度环，表现为上电/重进后先向前倾一下。*/
static void Balance_ClearCommandState(void)
{
	SpdCmdRaw = 0;
	SpdCmdQ4 = 0;
	PosCmdRaw = 0;
	PosErr_um = 0;
	BalThetaRef = 0;
	BalRateRef = 0;
	BalCurCmd = 0;
	BalYawCmd = 0;
}

void Menu_Enter(uint8_t State)
{
	MenuState = State;
	ISRError = 0;			//进入新菜单后从干净的超时标志开始，避免旧模式残留导致误判
	ISRErrorHold = 0;
	TestPWM = 0;
	CeSum = 0.0f;  CeCnt = 0;  CeLive = -1.0f;
	TeLive = -1;   IssLive = 0;  TeAvg = -1;

	ResistanceEstimator_SetEnable(0);	//切菜单先撤掉500Hz注入
	SpeedEstimator_Reset();				//清02G测速状态：PLL、HF+EMF、两段式
	SpdActL = 0;
	SpdActR = 0;

	if (State == MENU_CUR_CTRL || State == MENU_SPD_CTRL || State == MENU_BAL)
	{
		/*先清指令再使能：CurRef 是全局量，上一页退出时可能是满幅值，
		  若先使能再清，中间那几微秒 20kHz 电流环会照着旧指令出力*/
		CurRefL = 0;
		CurRefR = 0;
		CurrentLoop_SetEnable(1);		//进入即接管电机，零电流制动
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

	/*姿态界面：两段校准的进度从"先陀螺"重新开始，避免上次退出时停在第二段*/
	if (State == MENU_ATT)
	{
		AttCalStep = 0;
	}

	/*直立界面：进页面先停机，速度给定归零，等 K1 手动使能。
	   绝不自动起转——上电就闭环、车还拿在手里，是最容易出事的一种做法*/
	if (State == MENU_BAL)
	{
		SpdRefL = 0;
		SpdRefR = 0;
		BalYawRef = 0;						//转向目标也归零，避免上一页残留的摇杆值
		Balance_SetEnable(0, &PidSpd, &PidYaw);
		Balance_ClearCommandState();
	}

	/*02G 测速架构：速度页和直立页都打开500Hz注入和两段式测速。
	  直立页的SpeedLoop自身不输出电流，但SpdAct仍给Balance使用。*/
	if (State == MENU_SPD_CTRL || State == MENU_BAL)
	{
		HfiEnL = 1;							//进入先允许两轮注入，
		HfiEnR = 1;							//之后由两段式切换按轮关闭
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
	Balance_SetEnable(0, &PidSpd, &PidYaw);	//先撤直立环，它会持续写电流指令
	Balance_ClearCommandState();
	SpeedLoop_SetEnable(0);				//再撤速度环，否则它会在电流环关掉后继续写指令
	CurrentLoop_SetEnable(0);			//再关电流环，主循环才拿回电机控制权
	TestPWM = 0;
	SpeedEstimator_Reset();
	SpdActL = 0;
	SpdActR = 0;

	/*关电流环只是停止写 CCR，硬件仍保持上一次的值，必须显式清零才是短路制动*/
	Motor_SetDuty(1, 0);
	Motor_SetDuty(2, 0);

	Att_CalibFlag = 0;					//中止未完成的姿态零偏标定，下次进来重新开始
	Att_CalibKind = ATT_CAL_NONE;		//中止时把"正在校哪一步"一起清掉

	MenuState = MENU_MAIN;
}

int main(void)
{
	/*模块初始化*/
	OLED_Init();			//OLED初始化
	LED_Init();				//板载LED：TIM1中断存活指示，正常1Hz，1ms超时则10Hz快闪
	Key_Init();				//非阻塞式按键初始化

	IMUOK = LSM6DS3_Init();	//LSM6DS3初始化，返回1表示ID校验通过
	Att_Init();				//姿态解算初始化：清零偏/清融合累加器，必须在TIM1使能之前

	Motor_Init();			//电机初始化，内含PWM_Init，TIM3跑20kHz并输出ADC触发用的TRGO
	                        //上电即处于短路制动态
	/*07G：不初始化/不读取编码器，速度反馈来自 02G 两段式无感测速*/

	ADC_CurrentInit();		//电流采样初始化，依赖TIM3的TRGO，必须在Motor_Init之后
	ResistanceEstimator_Init();	//02G 电阻估计/MyHFI 初始化
	SpeedEstimator_Init();		//02G 测速模块：MyEMFCalculator/MyPLL/两段式
	CurrentLoop_Init();		//电流环初始化：给DMA1通道1开传输完成中断（20kHz），必须在ADC之后
	CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);	//反电动势前馈系数（已停用，函数体为空）
	SpeedLoop_Init();		//速度环PI、给定、使能状态
	Balance_Init();			//直立环初始化：默认停机，必须在Timer之前

	/*========== 四环 PID 参数：全部在这里填数字，模块内不再有增益宏 ==========
	  Q12：结构体里存的是 物理值×4096（Q1000 ÷1000 即物理值，Q12 = Q1000×4096/1000）
	  电流环：Kp 0.6943 CCR/mA、Ki·Ts 0.0384 CCR/mA每拍，输出限幅 ±3600CCR（满占空比）
	          按相位裕度 90° 重配：Kp=2.430V/A、Ki=2686/s，零点 176Hz、穿越 250Hz，
	          GM 27.3dB；1A 阶跃无过冲、2% 调节 3.85ms；Q12 为 2844、157
	  角度环：Kp [陀螺LSB/角度LSB]，纯 P（KdQ=0），输出限幅 ±BAL_RATE_MAX
	  角速度环：Kp [mA/陀螺LSB]、Ki·Ts [mA/陀螺LSB每拍]，输出限幅 ±1200mA
	  速度环：Kp [角度LSB/rpm]、Ki·Ts（Ts=50ms），输出限幅 ±1820（±10°）
	  转向环：Kp [mA/(0.1°/s)]、Ki·Ts（Ts=1ms），输出限幅 ±BAL_YAW_CUR_MAX(600mA)
	          ★ 量纲与 07C 不同：07C 是 mA/rpm（差速），不能照搬 tkp/tki 数值
	  位置环：Kp [角度LSB/mm]、Kd [角度LSB/mm(ΔE)]，输出限幅 ±1820（±10°）
	  ★ 07 定稿值（12-11 四次微调后实测最佳），左边是物理值、右边是这个数的实际含义：
	      akp  0.786  角度误差 1 LSB 给 0.786 陀螺LSB 目标角速度；40° 内不饱和
	      rkp  0.110  角速度误差 1 LSB 给 0.110 mA
	      rki  0.0012 每拍再叠 0.0012 mA/LSB ⇒ Ti = rkp/(rki/Ts) = 0.11/1.22 = 90ms
	      vkp  9.000  速度误差 1rpm 给 9 角度LSB（0.049°），202rpm 顶满 ±10°
	      vki  0.250  每 50ms 再叠 0.25 LSB/rpm ⇒ Ti = 9/(0.25/0.05) = 1.8s
	      tkp  0.200  偏航角速度误差 0.1°/s 给 0.200 mA；满杆 120°/s 给 240mA（上限 40%）
	      tki  0.002  每 1ms 再叠 0.002 mA/(0.1°/s) ⇒ Ti = 0.200/(0.002/0.001) = 100ms
	      poskp 0.488 位置误差 1mm 给 0.488 角度LSB（0.0027°），约 2mm 才出 1 LSB
	      poskd 0.366 位置误差每变化 1mm 再补 0.366 角度LSB，Kd/Kp=0.75
	  ★ vkp=9 时速度环是"饱和输出 + 低通摊斜坡"：起步误差远大于 202rpm，条件抗饱和
	    冻结积分，vki 只在误差落进 202rpm 以内才真正起作用；饱和期间增益由低通决定。
	  ★ 转向环 Ti 100ms，比速度环快 18 倍：反馈换成 1ms 的陀螺后，积分要吃掉
	    陀螺零偏残差与轮速差引起的稳态偏差。先按 tkp 0.200 / tki 0.002 上板，
	    若转向响应慢就加 tkp，若停车直线时左右慢摆就减 tkp，若稳态有固定偏差再加 tki。
	    轮距与绕 Z 惯量未实测，这两个数只是保守初值，见 README 调参一节。
	  ★ 位置环增益只有老项目（2 与 1.5 角度LSB/mm）的 1/4，Kd/Kp 保持老项目的 0.75：
	    0.488/0.366 为四次微调值（历次 2.000/3.000 → 0.977/0.732 → 0.488/0.366）；
	    位置环只负责几秒尺度的慢漂移，快动作交给速度环；
	    代价是 Kp<0.5 后 E 按整 mm 截断，位置保持死区约 ±2mm（见 README）。
	  下面填的是 Q12，由 Q1000 换算（×4096/1000 后四舍五入）：
	      786→3219、110→450、1.2→5、9000→36864、250→1024
	      200→819（tkp）、2→8（tki）、488→2000、366→1500、100→410
	========================================================================*/
	MyPID_Init(&PidCurL,  2844,  157,  0,    3600, 12);			//左轮电流环 PI，PM=90°（Kp=2.430 Ki=2686）
	MyPID_Init(&PidCurR,  2844,  157,  0,    3600, 12);			//右轮电流环 PI，PM=90°（Kp=2.430 Ki=2686）
	MyPID_Init(&PidAng,   20000, 0,    0,    BAL_RATE_MAX,  12);	//角度环 P，akp=4.883（KdQ 置 0）
MyPID_Init(&PidRate,  113,   1,    0,    BAL_CUR_MAX,   12);	//角速度环 PI，rkp=0.0276 rki=0.000244
MyPID_Init(&PidYaw,   819,   8,    0,    BAL_YAW_CUR_MAX, 12);	//转向环 PI，tkp=0.200 tki=0.002（1ms）
	MyPID_Init(&PidSpd,   36764, 1024, 0,    BAL_SPD_OUT_MAX, 12);	//速度环 PI，vkp=8.975 vki=0.250，输出限幅 ±10°
	MyPID_Init(&PidPos,   3000,   0,    3500, BAL_SPD_OUT_MAX, 12);	//位置环 PD，poskp=0.488 poskd=0.366（每mm给0.49/0.37角度LSB）
	Serial_Init();			//USART1（PA9/PA10）9600，示波帧走TXE中断，可收摇杆包
	CurAvg_Reset();			//滑动平均缓冲区用当前读数填满，避免上电后100ms内平均值偏小

	Timer_Init();			//定时器初始化，1ms定时中断一次（放在最后，保证前面模块都就绪）

	while (1)
	{
		MainLoopCnt ++;				//主循环心跳；若这行不再增加，说明主循环被卡住/饿死
		OLED_Clear();				//先清显存，避免上一次的长字符串留下残影

		KeyNum = Key_GetNum();		//获取键码，松手瞬间返回一次

		/*---------------- 上位机改目标转速/转向（两种格式都收） ----------------*/
		/*格式二（先查，精度高）：串口助手直接发数字，行尾\r\n
		  "100\r\n" 就是目标100rpm，分辨率1rpm、无死区、不乘9
		格式一（后查，兼容手机App）：[joystick,LH,LV,RH,RV]，LV/RH是±100百分比
		直立页例外：摇杆只改目标速度与转向，**不切界面**——一切界面 BalEn 就被清零，
		          车会直接拍地。LV 满量程映射到 ±MAX_SPEED_RPM（±400rpm），
		          RH 满量程映射到 ±BAL_YAW_SPD_MAX（±120.0°/s 偏航角速度）。
		其余界面收到指令仍会切进速度界面并使能速度环；
		注意这会打断正在进行的零点校准，校准期间别连上位机*/
		{
			/*在线调参，两种包都收，数值都是物理值×1000：
			  [pid,akp,1213]            本项目原来的写法
			  [slider,BalKp,1213]       参考工程上位机滑块的写法
			  摇杆包已单独分流，本函数只处理 pid/slider；调用顺序不再影响摇杆接收*/
			char PidName[12];			//要装下 "SpeedKp"，6字节会被截断
			int32_t PidVal;
			if (Serial_GetPidCmd(PidName, sizeof(PidName), &PidVal))
			{
				/*蓝牙/串口都走这条：短名 akp/akd/rkp/rki/tkp/tki/vkp/vki 直接用，
				  滑块式长名（参考工程的 BalKp/TurnKp/SpeedKp 之类）先映射成短名*/
				if      (strcmp(PidName, "BalKp")   == 0)	{strcpy(PidName, "akp");}
				else if (strcmp(PidName, "RateKp")  == 0)	{strcpy(PidName, "rkp");}
				else if (strcmp(PidName, "RateKi")  == 0)	{strcpy(PidName, "rki");}
				else if (strcmp(PidName, "TurnKp")  == 0)	{strcpy(PidName, "tkp");}
				else if (strcmp(PidName, "TurnKi")  == 0)	{strcpy(PidName, "tki");}
				else if (strcmp(PidName, "YawKp")   == 0)	{strcpy(PidName, "ykp");}
				else if (strcmp(PidName, "YawKi")   == 0)	{strcpy(PidName, "yki");}
				else if (strcmp(PidName, "SpeedKp") == 0)	{strcpy(PidName, "vkp");}
				else if (strcmp(PidName, "SpeedKi") == 0)	{strcpy(PidName, "vki");}
                else if      (strcmp(PidName, "RateKd")   == 0)	{strcpy(PidName, "rkd");}
                else if (strcmp(PidName, "BalKd")    == 0)	{strcpy(PidName, "akd");}
                else if (strcmp(PidName, "PositionKp") == 0)	{strcpy(PidName, "poskp");}
                else if (strcmp(PidName, "PositionKd") == 0)	{strcpy(PidName, "poskd");}
				Balance_SetGain(PidName, PidVal, &PidAng, &PidRate, &PidYaw, &PidSpd, &PidPos);
			}
		}
		{
			int16_t CmdSpd, CmdYaw;
			if (Serial_GetRpm(&CmdSpd))				//格式二：裸数字直接就是rpm
			{
				if (MenuState != MENU_SPD_CTRL)
				{
					Menu_Enter(MENU_SPD_CTRL);		//内部会把SpdRef清零并使能速度环
				}
				SpdRefL = CmdSpd;					//清零之后再写，顺序不能颠倒
				SpdRefR = CmdSpd;					//两轮同速前进/后退
			}
			/*格式一：左摇杆 LV 出 CmdSpd（rpm），右摇杆 RH 出 CmdYaw
			  （0.1°/s 偏航角速度目标，右转为正）。转向量只喂给直立页的转向环；
			  速度页没有转向环，它靠 SpeedLoop 给两轮各算一条电流，不做差速。
			  摇杆固定每 0.1s 取一次：中断里只保存最新完整包，这里到点才解析，
			  避免主循环被 OLED/printf 拖慢时旧包挡住新包造成丢包。*/
			if (Serial_JoyDueGet() && Serial_GetJoystick(&CmdSpd, &CmdYaw))
			{
				if (MenuState == MENU_BAL)
				{
					/*直立模式：摇杆直接当目标速度，不切界面。
					  Serial_GetJoystick 已按 ±100→±MAX_SPEED_RPM 换算过，两页同一个上限，
					  这里原样用，不再按比例缩放。
					  死区已在 Serial_GetJoystick 里做过（JOY_DEADZONE），这里不重复*/
					SpdRefL = CmdSpd;
					SpdRefR = CmdSpd;

					/*右摇杆已经在 Serial 里换成 ±BAL_YAW_SPD_MAX，这里直接当偏航目标。
					  回中时 CmdYaw=0，转向环把偏航角速度拉回 0，车走直线*/
					BalYawRef = CmdYaw;
				}
				else
				{
					if (MenuState != MENU_SPD_CTRL)
					{
						Menu_Enter(MENU_SPD_CTRL);
					}
					SpdRefL = CmdSpd;
					SpdRefR = CmdSpd;
					BalYawRef = 0;					//离开直立页后不让转向目标留着
				}
			}

			/*超时保护：SER_CMD_TIMEOUT_MS=0时Serial_CmdExpired()恒返回0，这段等于不存在
			  改成非0后，串口停止发指令超过该时间就把目标转速归零，防失控。
			  直立页也要管：摇杆推着车跑、手机掉线时目标速度必须自己回零*/
			if ((MenuState == MENU_SPD_CTRL || MenuState == MENU_BAL) && Serial_CmdExpired())
			{
				SpdRefL = 0;
				SpdRefR = 0;
				BalYawRef = 0;			//掉线后也不能保持转向，偏航目标一起回中
			}
		}

		/*---------------- 按键处理：只处理当前菜单对应的按键 ----------------*/
		switch (MenuState)
		{
			case MENU_MAIN:
				if (KeyNum == 1)	//K1：进入直立环（主用界面）
				{
					Menu_Enter(MENU_BAL);
				}
				else if (KeyNum == 2)	//K2：进入俯仰角解算界面
				{
					Menu_Enter(MENU_ATT);
				}
				else if (KeyNum == 3)	//K3：进入速度控制
				{
					Menu_Enter(MENU_SPD_CTRL);
				}
				else if (KeyNum == 4)	//K4：进入电流零点校准
				{
					Menu_Enter(MENU_CAL);
				}
				break;
			case MENU_SPD_CTRL:
				/*K2/K3手动改速 = 退出上位机接管，之后串口指令的超时保护不再清零*/
				if (KeyNum == 2 || KeyNum == 3)	{Serial_CmdRelease();}
				if (KeyNum == 1)	//K1：转电流闭环页（测电流环用）
				{
					Menu_Enter(MENU_CUR_CTRL);
				}
                if (KeyNum == 2)	//K2：速度指令加100
				{
					if (SpdRefL < MAX_SPEED_RPM && SpdRefR < MAX_SPEED_RPM) {SpdRefL += 100;SpdRefR += 100;}
					else {SpdRefL = MAX_SPEED_RPM;SpdRefR = MAX_SPEED_RPM;}
				}
				else if (KeyNum == 3)	//K3：速度指令减100
				{
					if (SpdRefL > -MAX_SPEED_RPM && SpdRefR > -MAX_SPEED_RPM) {SpdRefL -= 100;SpdRefR -= 100;}
					else {SpdRefL = -MAX_SPEED_RPM;SpdRefR = -MAX_SPEED_RPM;}
				}
				else if (KeyNum == 4)	//K4：退出
				{
					Menu_Quit();
				}
				break;

			case MENU_BAL:
				if (KeyNum == 1)	//K1：启停
				{
					if (BalEn)
					{
						Balance_SetEnable(0, &PidSpd, &PidYaw);	//停止：清指令并短路制动
						Balance_ClearCommandState();				//Cmd/P/角度指令滤波一起清，下次启动从0开始
						SpeedLoop_ResetRamp();						//实际速度指令回零
					}
					else if (IMUOK)
					{
						Balance_ClearCommandState();				//先清旧输出/滤波器状态，再使能
						SpeedLoop_ResetRamp();						//从0开始加速，不能沿用停机前的指令
						Balance_SetEnable(1, &PidSpd, &PidYaw);	//启动：清速度/转向积分、清指令后闭环
						MyPID_Reset(&PidRate);						//角速度环积分也要清，否则一使能就踢一脚
						MyPID_Reset(&PidAng);
						MyPID_Reset(&PidPos);						//位置环首拍不出假微分
						PosErr_um = 0;
						PosCmdRaw = 0;
					}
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
				if (KeyNum == 2)		//K2：把当前100点(100ms)平均当作零电流基准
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
				/*两段校准：第一次按 K1 只校陀螺（与姿态无关，静止不转即可），
				  第二次按 K1 只校加速度计（须把车摆成物理直立）。
				  校准进行中不接受 K1，避免半路把采样重来；要中止按 K4 返回主界面*/
				if (KeyNum == 1 && !Att_CalibFlag)
				{
					if (AttCalStep == 0)
					{
						Att_StartCalib(ATT_CAL_GYRO);
						AttCalStep = 1;				//下一次 K1 做加速度计
					}
					else
					{
						Att_StartCalib(ATT_CAL_ACC);
						AttCalStep = 0;				//两步都做完了，下次重新从陀螺开始
					}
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
		if (MenuState == MENU_CUR_CTRL || MenuState == MENU_SPD_CTRL || MenuState == MENU_BAL)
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
			OLED_Printf(0, 0,  OLED_8X16, "07G Balance");
	OLED_Printf(0, 16, OLED_6X8,  "9k6 40Hz IMU 1k");	//版本标记：串口波特率、示波帧率、IMU采样率
			OLED_Printf(0, 24, OLED_6X8,  "K1:Balance");
			OLED_Printf(0, 32, OLED_6X8,  "K2:Att K3:Speed");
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
			OLED_Printf(0,  0, OLED_6X8, "Speed Ctrl 07G");
			OLED_Printf(0,  8, OLED_6X8, "RefRPM :L%+05d R%+05d", SpdRefCmdL, SpdRefCmdR);
			OLED_Printf(0, 16, OLED_6X8, "ActRPM :L%+05d R%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 24, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurRefL, CurRefR);
			OLED_Printf(0, 32, OLED_6X8, "L%5.2fV R%5.2fV", CurDutyL/3600.0f*12.6f, CurDutyR/3600.0f*12.6f);
			OLED_Printf(0, 40, OLED_6X8, "R mOhm:L%4d R%4d", RIdL_mOhm, RIdR_mOhm);
//			OLED_Printf(0, 48, OLED_6X8, "K2:+10 K3:-10");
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
		else if (MenuState == MENU_BAL)
		{
			/*状态 + 当前两轮测速段：H=HF+EMF，P=PLL。
			  增益全部靠蓝牙回读，屏幕让位给实测数据。*/
			if (BalEn)			{OLED_Printf(0, 0, OLED_6X8, "RUN L%c R%c",
			                                      SenModeL ? 'P' : 'H', SenModeR ? 'P' : 'H');}
			else if (BalFall)	{OLED_Printf(0, 0, OLED_6X8, "FALL L%c R%c",
			                                      SenModeL ? 'P' : 'H', SenModeR ? 'P' : 'H');}
			else				{OLED_Printf(0, 0, OLED_6X8, "STOP L%c R%c",
			                                      SenModeL ? 'P' : 'H', SenModeR ? 'P' : 'H');}

			/*实测融合角、最终角度指令 Ref（速度/位置环输出经低通后），单位0.1°*/
			OLED_Printf(0, 8, OLED_6X8, "Pitch%+05d Ref%+05d",
			            Att_ToDeg10(Att_Pitch16), Att_ToDeg10(BalThetaRef));

			/*目标/实测偏航角速度，单位°/s（内部0.1°/s，显示成一位小数）
			  格式：Yaw+012.0/+011.9d/s，目标在前、实测在后*/
			OLED_Printf(0,  16, OLED_6X8, "Yaw");
			Yaw_ShowDps(24, 16, BalYawRef);
			OLED_Printf(60, 16, OLED_6X8, "/");
			Yaw_ShowDps(66, 16, BalYawAct);
			OLED_Printf(102,16, OLED_6X8, "d/s");

			/*共模电流（直立环）与差动电流（转向环），mA*/
			OLED_Printf(0, 24, OLED_6X8, "I%+05d YI%+05d", BalCurCmd, BalYawCmd);
			OLED_Printf(0, 32, OLED_6X8, "Spd%+04d Act%+04d", SpdRefCmdL, SpdActL);
			/*诊断行：卡死时看最后显示的TIM1中断占用/是否超时，以及两轮当前测速段*/
			OLED_Printf(0, 40, OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			/*角度指令来源：Cmd=速度/位置环合成输出(低通前)，P=位置环输出，单位角度LSB*/
			OLED_Printf(0, 48, OLED_6X8, "Cmd%+05d P%+05d", SpdCmdRaw, PosCmdRaw);
			OLED_Printf(0, 56, OLED_6X8, "T%05d J%04d", MainLoopCnt, Serial_JoyRxCnt);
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
				  符号判据：前倾时 AY 与 GX 同时为负（本板实测），经 Attitude.h 的两个
				  SIGN 宏（同为 +1）后仍同号，才能直接互补融合；两者若符号相反，
				  说明轴选反或 SIGN 宏配错。本页是原始值，不随 SIGN 宏变化*/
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

				/*零偏：前向加速度、竖直加速度、俯仰陀螺、偏航陀螺。
				  竖直轴的理想值是1g=16393，但这里存的是"实测减1g"，所以接近0才正常；
				  末尾 Y 是 GZ 零偏（07D 新增），转向环靠它消掉慢自转*/
				OLED_Printf(0, 40, OLED_6X8, "Ofs %+05d%+05d", Att_Offset[0], Att_Offset[1]);
				OLED_Printf(0, 48, OLED_6X8, "OfsG%+05d Y%+05d", Att_Offset[2], Att_OffsetYaw);
			}

			if (Att_CalibFlag && Att_CalibKind == ATT_CAL_GYRO)
			{
				OLED_Printf(0, 56, OLED_6X8, "CAL-G%4d/1000", Att_CalibCnt);
			}
			else if (Att_CalibFlag)
			{
				OLED_Printf(0, 56, OLED_6X8, "CAL-A%4d/1000", Att_CalibCnt);
			}
			else if (AttRawView)
			{
				OLED_Printf(0, 56, OLED_6X8, (AttCalStep == 0) ? "K1:CAL-G K2:Ang" : "K1:CAL-A K2:Ang");
			}
			else
			{
				OLED_Printf(0, 56, OLED_6X8, (AttCalStep == 0) ? "K1:CAL-G K2:Raw" : "K1:CAL-A K2:Raw");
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

		/*示波帧两列：目标转速(rpm，限速后控制目标的两轮平均)、
		  实际转速(rpm，两轮平均)。仍按40Hz发（SerDue），TXE中断非阻塞发送。*/
		if (SerDue)
		{
			SerDue = 0;
			Serial_SendScope((int16_t)(((int32_t)SpdRefCmdL + SpdRefCmdR) / 2),
			                 (int16_t)(((int32_t)SpdActL + SpdActR) / 2));
		}

		/*OLED更新*/
		OLED_Update();
	}
}

void TIM1_UP_IRQHandler(void)
{
	uint8_t Do1ms;

	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
	/*定时中断函数1ms自动执行一次（1kHz）*/
		/*进入中断后立刻清标志位，这样退出前再查标志，就能判断ISR是否执行超时*/
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		/*---------------- 1kHz 段：IMU 读取 + 每轴一阶低通 ----------------*/
		/*一次突发读12字节，含片选开销约70us，占1ms周期的7%；
		  20kHz电流环抢占优先级更高，SPI传到一半也能被它打断，不影响PWM节拍*/
		if (IMUOK)			//IMU初始化成功才读取，避免对空总线发SPI
		{
			LSM6DS3_ReadAxes(AccRaw, GyroRaw);

			/*六轴各做一次 τ=2ms 的一阶低通：压制1kHz采样带内的传感器噪声，
			  再交给1kHz姿态解算，解算和所有控制环的周期保持不变*/
			Att_FilterAxes(AccRaw, GyroRaw);
		}

		/* TIM1 已改回 1kHz：每次中断就是 1ms 节拍，不再分频 */
		Do1ms = 1;

		if (Do1ms)
		{
			if (ISRErrorHold > 0)
			{
				ISRErrorHold --;
				if (ISRErrorHold == 0)	{ISRError = 0;}
			}
			Key_Tick();			//调用按键模块的Tick函数，内部20ms采样一次
			Serial_CmdTick();	//上位机指令保持计时，SER_CMD_TIMEOUT_MS=0时是空函数（无代码）
			Serial_JoyTick();	//摇杆固定 0.1s 处理一次的节拍（100ms）
			/*示波帧仍按25ms(40Hz)发一次，与原来阻塞printf的发送节奏一致：
			  9600下一帧21~22ms，留约3ms空闲，避免连续发送挤掉蓝牙/上位机接收*/
			SerDiv += 1;
			if (SerDiv >= SER_PERIOD_MS)
			{
				SerDiv -= SER_PERIOD_MS;
				SerDue = 1;
			}

			/* 诊断：TIM1中断存活 + 主循环存活指示。
			   正常：1Hz慢闪；以下任一情况：10Hz快闪：
			  · ISRError=1（TIM1 ISR 超过1ms）；
			  · MainLoopCnt 连续500ms没有变化（主循环被卡住/饿死）。
			   LED 不闪才是 CPU 挂死；卡死时看 LED 慢/快可区分主循环是否还在跑。 */
			{
				static uint16_t LedDiv;
				static uint16_t LastMainCnt;
				static uint16_t MainStaleCnt;
				uint8_t MainDead;
				uint16_t LedPeriod;

				if (MainLoopCnt != LastMainCnt)
				{
					LastMainCnt = MainLoopCnt;
					MainStaleCnt = 0;
				}
				else if (MainStaleCnt < 1000)
				{
					MainStaleCnt ++;
				}
				MainDead = (MainStaleCnt >= 500) ? 1 : 0;	//500×1ms=500ms
				LedPeriod = (ISRError != 0 || MainDead) ? 50 : 500;

				if (++ LedDiv >= LedPeriod)
				{
					LedDiv = 0;
					LED_Turn();
				}
			}

			/*02G 测速：每1ms对 HF+EMF 低速输出做一阶平滑；每10ms做
			  两段式切换（SenSpd/SenMode/HfiEn）。*/
			SpeedEstimator_Tick1ms();
			SpdDiv ++;
			if (SpdDiv >= 10)
			{
				SpdDiv = 0;
				SpeedEstimator_Update10ms();
			}

			if (IMUOK)
			{
				/*姿态解算：减零偏 → 加速度计 atan2 → 陀螺单拍增量 → 自适应互补滤波
			  吃的是1kHz低通后的最新值，积分步长1ms（陀螺增量系数按1ms算），
			  所以本函数必须留在1ms节拍里，不能改到更慢的节拍
				  纯整数约8~10us，1ms预算内余量充足*/
				Att_Update(Att_AccFlt, Att_GyroFlt);
			}

			/*偏航角速度：Att_YawRaw 是已减零偏的 GZ（陀螺LSB，右转为负），
			  这里换成 0.1°/s 并翻成"右转为正"，供 1ms 转向环和 OLED 使用。
			  换算只做整数乘除，不引入浮点；即使 IMU 未就绪也只是读到 0*/
			BalYawAct = YawRate_FromGyro(Att_YawRaw);

			/*直立环 1ms：四环里最内三段一次跑完
			  速度环指令低通 → 角度环 P（θ→ωref）→ 角速度环 PI（ω→电流）
			  角速度吃 Att_GyroRaw（就是 OLED 上的 GX），两路先乘 BAL_TH_SIGN 统一极性*/
			{
				int32_t th   = (int32_t)BAL_TH_SIGN * (int32_t)Att_Pitch16 - BAL_MECH_CENTER;
				int16_t gyro = (int16_t)((int32_t)BAL_TH_SIGN * (int32_t)Att_GyroRaw);

				BalTheta = (int16_t)th;

				if (BalEn)
				{
					/*倒地保护：倾角超过 ±40° 直接停机，否则电机会拖着车满地跑*/
					if (th > BAL_FALL_LSB || th < -BAL_FALL_LSB)
					{
						BalFall = 1;
						Balance_SetEnable(0, &PidSpd, &PidYaw);
						Balance_ClearCommandState();
						SpeedLoop_ResetRamp();
					}
					else
					{
						/*速度环输出为正=希望前倾加速，所以这里不取反；
						  低通把 50ms 一跳的台阶平滑成等效 τ≈15ms 的斜坡*/
						BalThetaRef = PitchRef_Filter(SpdCmdRaw, &SpdCmdQ4);

						/*角度环：前倾过头（θ>θref）时给出负的目标角速度，即"往回转"*/
						BalRateRef  = AngleLoop_Update(BalThetaRef, BalTheta, &PidAng);

						/*角速度环：GX 比目标更负时输出正电流，把车轮往前送
						  （本环对象是负增益，误差在函数里取了反）*/
						BalCurCmd   = RateLoop_Update(BalRateRef, gyro, &PidRate);

						if (BalCurCmd >  BAL_CUR_MAX)	{BalCurCmd =  BAL_CUR_MAX;}
						if (BalCurCmd < -BAL_CUR_MAX)	{BalCurCmd = -BAL_CUR_MAX;}

						/*转向环 1ms：偏航角速度误差 --> 差动电流 ΔI。
						  反馈是刚换算好的 BalYawAct，不再用 50ms 的编码器差速；
						  目标为 0 时把车拉回"不转"，目标为正时向右转*/
						BalYawCmd = YawLoop_Update(BalYawRef, BalYawAct, &PidYaw);

						/*转向环并联合成：直立环给"共模"电流（两轮同向，管前后平衡），
						  转向环给"差模"电流（左加右减，管左右转向），互不干扰。
						  合成后单独钳位：否则平衡大电流叠加转向大电流，
						  单轮会冲到 BalCurCmd+BalYawCmd=1800mA，超出电流环的整定范围*/
						{
							int32_t curL = (int32_t)BalCurCmd + (int32_t)BalYawCmd;
							int32_t curR = (int32_t)BalCurCmd - (int32_t)BalYawCmd;

							if (curL >  CL_REF_MAX)	{curL =  CL_REF_MAX;}
							if (curL < -CL_REF_MAX)	{curL = -CL_REF_MAX;}
							if (curR >  CL_REF_MAX)	{curR =  CL_REF_MAX;}
							if (curR < -CL_REF_MAX)	{curR = -CL_REF_MAX;}

							CurRefL = (int16_t)curL;
							CurRefR = (int16_t)curR;
						}
					}
				}
				else
				{
					BalCurCmd  = 0;
					BalRateRef = 0;
					BalYawCmd  = 0;			//停机时差动电流必须是 0，否则转向环状态残留
				}
			}

			/*电流采样与100点滑动平均：1ms进入一次（100×1ms=100ms），每次替换CurSampleIdx位置上最旧的样本，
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

			/*示波帧由主循环中的 Serial_SendScope() 通过 TXE 中断非阻塞发送，
			  主循环不再使用阻塞 printf，因此 USART1 只有这一条发送通道，
			  不会出现“阻塞 printf 与中断逐字节发送交叠”的问题*/

			/*07F 的速度环仍是50ms；速度指令先做非对称限速，SpdAct在
			  SpeedLoop_Update 里取两段式 SenSpd*/
			SlowDiv ++;
			if (SlowDiv >= 50)
			{
				SlowDiv = 0;

				/*速度指令非对称限速：加速100rpm/s，减速不限。
				  只有速度环或直立环运行时才推进，停机时保持0，避免
				  停机期间目标值把 SpdRefCmd 偷偷拉高。*/
				if (SpdLoopEn || BalEn)
				{
					SpeedLoop_UpdateRamp();
				}

				/*先把两段式 SenSpd 转成 SpdAct，再做速度 PI*/
				SpeedLoop_Update();

				/*直立页：速度环的输出不是电流而是倾角指令，走另一条路
				  两者互斥——直立页里 SpeedLoop 是关的，速度页里 BalEn 是 0*/
				if (BalEn)
				{
					int16_t spdRefAvg = (int16_t)(((int32_t)SpdRefCmdL + SpdRefCmdR) / 2);
					int16_t spdActAvg = (int16_t)(((int32_t)SpdActL + SpdActR) / 2);
					int16_t spdGyro   = (int16_t)((int32_t)BAL_TH_SIGN * (int32_t)Att_GyroRaw);
					int32_t leanSum;

					/*轮速修正：IMU 距轮轴 8.4cm，车体俯仰时 IMU 的切向速度 ω·r
					  会算进轮速，真实车速 = 编码器轮速 + ω·r。
					  前倾为正时 ω>0，修正量为正，直接相加；
					  修正后的值与位置误差共用，位移积分也按真实车速走*/
					spdActAvg = (int16_t)((int32_t)spdActAvg +
					                      (((int32_t)spdGyro * BAL_SPD_OMEGA_R_Q16) >> 16));

					/*位置误差：直接累加"目标位移-实际位移"的增量，不做双累加器
					  1rpm 在 50ms 内走 π×65mm/60×0.05 = 170.17µm，Q10 定标*/
					PosErr_um += ((int32_t)(spdRefAvg - spdActAvg) * POS_UM_PER_RPM_Q10) >> 10;
					if (PosErr_um >  POSERR_LIMIT_UM)	{PosErr_um =  POSERR_LIMIT_UM;}
					if (PosErr_um < -POSERR_LIMIT_UM)	{PosErr_um = -POSERR_LIMIT_UM;}

					SpdCmdRaw = SpeedLoop_PitchUpdate(spdRefAvg, spdActAvg, &PidSpd);
					PosCmdRaw = PositionLoop_Update(PosErr_um / 1000, &PidPos);

					/*并联叠加：位置环只补"慢漂移"，与速度环共用同一个倾角指令上限*/
					leanSum = (int32_t)SpdCmdRaw + (int32_t)PosCmdRaw;
					if (leanSum >  BAL_SPD_OUT_MAX)	{leanSum =  BAL_SPD_OUT_MAX;}
					if (leanSum < -BAL_SPD_OUT_MAX)	{leanSum = -BAL_SPD_OUT_MAX;}
					SpdCmdRaw = (int16_t)leanSum;

					/*转向环已搬到 1ms 分支：反馈量是 GZ 偏航角速度，不再用这里的
					  50ms 编码器差速。50ms 分支只负责速度/位置/轮速修正*/
				}

			}
		}	/*1ms 节拍结束*/

		/*TIM1 1ms任务：电阻后台与单侧轮测速更新。
		  电阻后台每1ms调用一次，新的2ms窗更新平均U/I和在线R；
		  SpeedEstimator 每1ms只更新一侧轮（左右交替），单轮仍2ms，
		  每拍最多2次 CalcRpm（在线R算HF + 宏R算PLL粗估）。*/
		if (Do1ms)
		{
			(void)ResistanceEstimator_BackgroundTask();

			if (MenuState == MENU_SPD_CTRL || MenuState == MENU_BAL)
			{
				SpeedEstimator_UpdateOneWheel(RIdMeanUL_mV, RIdMeanIL_mA,
				                              RIdL_mOhm,
				                              RIdMeanUR_mV, RIdMeanIR_mA,
				                              RIdR_mOhm);
			}
		}

		/*退出前再次检查标志位：若已置1，说明本次ISR执行时间超过了1ms，发生了中断重叠*/
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			ISRError = 1;							//标记中断重叠
			ISRErrorHold = 500;						//1ms一拍，保持500ms，让OLED/LED能显示最近一次超时
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);	//清标志，避免中断连续触发导致主函数饿死
		}

		/*退出前读取计数器的值，此值即ISR占用时间（TIM1计数时钟1MHz，1个计数=1us）*/
		/*注意该值包含中断响应延迟，比实际代码耗时要大1~2us；周期1ms，读数应远小于1000*/
		ISRTime = TIM_GetCounter(TIM1);
	}
}
