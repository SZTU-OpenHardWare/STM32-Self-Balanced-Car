#include "stm32f10x.h"                  // Device header
#include "PWM.h"                        // 引入PWM_ARR

/*ADC采样点位置：CCR4是绝对计数值，周期中点=PWM_ARR/2=750（约10.4us）*/
/*这个值只影响ADC在20.8us周期里的采样时刻，不影响占空比*/
/*注意：它是绝对值不是比例，且必须小于PWM_ARR，否则CNT永远到不了、ADC不再触发*/
#define PWM_ADC_TRIG_CCR4	(PWM_ARR / 2)

/**
  * 函    数：PWM初始化
  * 参    数：无
  * 返 回 值：无
  */
void PWM_Init(void)
{
	/*开启时钟*/
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);			//开启TIM3的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);			//开启GPIOA的时钟
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);							//将PA6和PA7引脚初始化为复用推挽输出	
																	//受外设控制的引脚，均需要配置为复用模式
	
	/*配置时钟源*/
	TIM_InternalClockConfig(TIM3);		//选择TIM3为内部时钟，若不调用此函数，TIM默认也为内部时钟
	
	/*时基单元初始化*/
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;				//定义结构体变量
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;     //时钟分频，选择不分频，此参数用于配置滤波器时钟，不影响时基单元功能
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; //计数器模式，选择向上计数
	TIM_TimeBaseInitStructure.TIM_Period = PWM_ARR - 1;				//计数周期，即ARR的值
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;				//预分频器，即PSC的值，不分频
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;            //重复计数器，高级定时器才会用到
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);             //将结构体变量交给TIM_TimeBaseInit，配置TIM3的时基单元
	
	/*输出比较初始化*/
	TIM_OCInitTypeDef TIM_OCInitStructure;							//定义结构体变量
	TIM_OCStructInit(&TIM_OCInitStructure);                         //结构体初始化，若结构体没有完整赋值
	                                                                //则最好执行此函数，给结构体所有成员都赋一个默认值
	                                                                //避免结构体初值不确定的问题
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;               //输出比较模式，选择PWM模式1
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;       //输出极性，选择为高，若选择极性为低，则输出高低电平取反
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;   //输出使能
	TIM_OCInitStructure.TIM_Pulse = 0;		//CCR                   //初始的CCR值
	TIM_OC1Init(TIM3, &TIM_OCInitStructure);                        //将结构体变量交给TIM_OC1Init，配置TIM3的输出比较通道1
	TIM_OC2Init(TIM3, &TIM_OCInitStructure);                        //将结构体变量交给TIM_OC2Init，配置TIM3的输出比较通道2

	/*输出比较通道4：只为ADC提供采样点刻度，不驱动任何引脚*/
	/*CH4的默认引脚是PB1，本板PB1接LSM6DS3的SCx（保持GPIO推挽输出低电平）*/
	/*只要不把PB1配成复用推挽，CH4的信号就不会跑到引脚上*/
	TIM_OCStructInit(&TIM_OCInitStructure);                         //重新赋默认值，避免沿用通道1/2的PWM1模式
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM2;               //PWM模式2：CNT小于CCR4时为低，CNT大于等于CCR4时翻高
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;   //必须使能CC4E，否则OC4REF不动作
	TIM_OCInitStructure.TIM_Pulse = PWM_ADC_TRIG_CCR4;              //采样点位置
	TIM_OC4Init(TIM3, &TIM_OCInitStructure);                        //配置TIM3的输出比较通道4

	/*把OC4REF选作TRGO输出；ADC1以T3_TRGO为触发源，OC4REF的上升沿正好在CNT=CCR4处*/
	/*STM32F1的ADC1只认T1_CC1/CC2/CC3、T2_CC2、T3_TRGO、T4_CC4，PWM在TIM3故只能走TRGO*/
	TIM_SelectOutputTrigger(TIM3, TIM_TRGOSource_OC4Ref);
	
	/*TIM使能*/
	TIM_Cmd(TIM3, ENABLE);			//使能TIM3，定时器开始运行
}

/**
  * 函    数：PWM设置CCR1，对应PA6引脚
  * 参    数：Ccr 要写入的CCR1的值，范围：0~PWM_ARR(3600)
  * 返 回 值：无
  * 注意事项：CCR1和ARR共同决定占空比，此函数写入的是计数值而不是百分比
  *           占空比Duty = Ccr / (ARR + 1)，上层用百分比的请走Motor_SetPWM
  */
void PWM_SetCompare1(uint16_t Ccr)
{
	TIM_SetCompare1(TIM3, Ccr);			//设置CCR1的值
}

/**
  * 函    数：PWM设置CCR2，对应PA7引脚
  * 参    数：Ccr 要写入的CCR2的值，范围：0~PWM_ARR(3600)
  * 返 回 值：无
  * 注意事项：CCR2和ARR共同决定占空比，此函数写入的是计数值而不是百分比
  *           占空比Duty = Ccr / (ARR + 1)，上层用百分比的请走Motor_SetPWM
  */
void PWM_SetCompare2(uint16_t Ccr)
{
	TIM_SetCompare2(TIM3, Ccr);			//设置CCR2的值
}
