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
