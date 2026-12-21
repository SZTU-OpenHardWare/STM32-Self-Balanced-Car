#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "Motor.h"

/**
  * 函    数：直流电机初始化
  * 参    数：无
  * 返 回 值：无
  */
void Motor_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);	//开启GPIOB的时钟
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);					//将PB12、PB13、PB14和PB15引脚初始化为推挽输出
	
	PWM_Init();												//初始化直流电机的底层PWM

	/*上电即进入短路制动：TB6612的IN1=IN2=H使两个下桥臂同时导通，电机绕组被短接*/
	/*此时CCR=0，PWM引脚为低电平，配合IN1=IN2=H不会有任何驱动输出*/
	GPIO_SetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
}

/**
  * 函    数：直流电机设置占空比（计数值入口）
  * 参    数：n 指定左电机还是右电机，范围：1（左电机），2（右电机）
  * 参    数：Duty 要写入的PWM计数值，范围：-PWM_ARR~PWM_ARR（负数为反转），0为短路制动
  * 返 回 值：无
  * 说    明：电流环以20kHz直接写CCR，用它不需要经过百分比换算
  */
void Motor_SetDuty(uint8_t n, int16_t Duty)
{
	if (n == 1)			//指定左电机
	{
		if (Duty > 0)							//正转
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_12);	//PB12置高电平
			GPIO_ResetBits(GPIOB, GPIO_Pin_13);	//PB13置低电平
			PWM_SetCompare1((uint16_t)Duty);	//设置PWM计数值
		}
		else if (Duty < 0)					//反转
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_12);	//PB12置低电平
			GPIO_SetBits(GPIOB, GPIO_Pin_13);	//PB13置高电平
			PWM_SetCompare1((uint16_t)(-Duty));	//设置PWM计数值
		}
		else								//为0：短路制动
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_12);	//PB12置高电平
			GPIO_SetBits(GPIOB, GPIO_Pin_13);	//PB13置高电平
			PWM_SetCompare1(0);					//占空比清零，两个下桥臂同时导通，绕组短接
		}
	}
	else if (n == 2)	//指定右电机
	{
		if (Duty > 0)							//正转
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_14);	//PB14置低电平
			GPIO_ResetBits(GPIOB, GPIO_Pin_15);	//PB15置高电平
			PWM_SetCompare2((uint16_t)Duty);	//设置PWM计数值
		}
		else if (Duty < 0)					//反转
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_14);	//PB14置高电平
			GPIO_SetBits(GPIOB, GPIO_Pin_15);	//PB15置低电平
			PWM_SetCompare2((uint16_t)(-Duty));	//设置PWM计数值
		}
		else								//为0：短路制动
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_14);	//PB14置高电平
			GPIO_SetBits(GPIOB, GPIO_Pin_15);	//PB15置高电平
			PWM_SetCompare2(0);					//占空比清零，两个下桥臂同时导通，绕组短接
		}
	}
}

/**
  * 函    数：直流电机设置PWM（百分比入口）
  * 参    数：n 指定左电机还是右电机，范围：1（左电机），2（右电机）
  * 参    数：PWM 要设置的PWM值，范围：-100~100（负数为反转），0为短路制动
  * 返 回 值：无
  * 说    明：内部按PWM_ARR/100换算成计数值，再交给Motor_SetDuty
  */
void Motor_SetPWM(uint8_t n, int8_t PWM)
{
	Motor_SetDuty(n, (int16_t)PWM * (PWM_ARR / 100));
}

/*占空比由电流环或主循环持有，这里是同一批全局量*/
extern volatile int16_t CurDutyL, CurDutyR;

volatile int16_t EmfSpdL, EmfSpdR;			//反电动势测速结果，输出轴 rpm

/**
  * 函    数：由反电动势估算输出轴转速
  * 参    数：n          1=左轮，2=右轮
  * 参    数：Current_mA 该路实测电流，mA
  * 返 回 值：输出轴转速，rpm；同时写入 EmfSpdL/EmfSpdR
  * 说    明：U = I·Ra + Ce·n，故 n = (U - I·Ra)/Ce。
  *           U 由该路当前 CCR 按母线电压换算，I·Ra 是电阻压降，
  *           余下的就是反电动势。低速时电阻压降占比大，Ra 的误差直接进结果。
  *           Ra、Ce 两轮各取各的（Motor.h 里 _L/_R 两组），左右实测差 10% 以上，
  *           共用一组会让一路估快、一路估慢。
  */
int16_t GetSpeed_FromEMF(int8_t n, int16_t Current_mA)
{
	int32_t Duty, UMv, DropMv, Rpm, RaMohm, CeUv;

	/*左右电机分开取参数：实测 Ra 差 21%、Ce 差 3%，共用一个值会让两路估速各偏一头*/
	if (n == 1)	{Duty = (int32_t)CurDutyL;  RaMohm = EMF_RA_MOHM_L;  CeUv = EMF_CE_UV_PER_RPM_L;}
	else		{Duty = (int32_t)CurDutyR;  RaMohm = EMF_RA_MOHM_R;  CeUv = EMF_CE_UV_PER_RPM_R;}
	UMv    = Duty * EMF_VBUS_MV / PWM_ARR;					//电枢端电压，mV
	DropMv = (int32_t)Current_mA * RaMohm / 1000;		//电阻压降，mV
	Rpm    = (UMv - DropMv) * 1000 / CeUv;

	if (Rpm >  32767)	{Rpm =  32767;}
	if (Rpm < -32768)	{Rpm = -32768;}

	if (n == 1)	{EmfSpdL = (int16_t)Rpm;}
	else		{EmfSpdR = (int16_t)Rpm;}

	return (int16_t)Rpm;
}

/**
  * 函    数：用2ms同步平均电压、电流和在线R估算输出轴转速
  * 参    数：n       1=左轮，2=右轮
  * 参    数：UmV     2ms平均端电压，mV（实际总CCR，含PI+注入）
  * 参    数：ImA     2ms平均电流，mA
  * 参    数：RaMohm  在线修正后的电枢电阻，mΩ；<=0 时退回冷态宏
  * 返 回 值：输出轴 rpm，同时写 EmfSpdL/EmfSpdR
  * 说    明：U = I·R + Ce·n，故 n = (U − I·R)/Ce。
  *           2ms 正好是 500Hz 注入的一个周期，平均后注入交流分量被扣掉；
  *           R 用高频注入实时估出的值，避免铜温漂造成的测速偏置。
  */
int16_t GetSpeed_FromEMF_Avg(int8_t n, int16_t UmV, int16_t ImA, int16_t RaMohm)
{
	int32_t DropMv, Rpm, CeUv;

	if (RaMohm <= 0)
	{
		RaMohm = (n == 1) ? EMF_RA_MOHM_L : EMF_RA_MOHM_R;
	}
	CeUv = (n == 1) ? EMF_CE_UV_PER_RPM_L : EMF_CE_UV_PER_RPM_R;

	DropMv = (int32_t)ImA * (int32_t)RaMohm / 1000;
	Rpm    = ((int32_t)UmV - DropMv) * 1000 / (int32_t)CeUv;

	if (Rpm >  32767)	{Rpm =  32767;}
	if (Rpm < -32768)	{Rpm = -32768;}

	if (n == 1)	{EmfSpdL = (int16_t)Rpm;}
	else		{EmfSpdR = (int16_t)Rpm;}

	return (int16_t)Rpm;
}
