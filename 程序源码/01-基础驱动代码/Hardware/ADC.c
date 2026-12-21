#include "stm32f10x.h"                  // Device header
#include "ADC.h"

/**
  * 触发链说明：
  * PWM在TIM3的CH1/CH2（PA6/PA7），20kHz，一个周期50us；
  * ADC1的外部触发源只能选T1_CC1/CC2/CC3、T2_CC2、T3_TRGO、T4_CC4（见stm32f10x_adc.h），
  * TIM2被左轮编码器占用，所以这里只能用TIM3_TRGO；
  * PWM.c里把TIM3的CH4配成PWM模式2并作为TRGO输出，CH4不接引脚，
  * 其CCR4就是采样点位置，OC4REF的上升沿在CNT=CCR4处，ADC就在这一刻启动转换。
  */

/*DMA搬运的目标缓冲区，每次触发后按顺序填入两个通道的结果*/
/*ADC_Value[0]=左(ADC1_IN2/PA2)，ADC_Value[1]=右(ADC1_IN3/PA3)*/
volatile uint16_t ADC_Value[2];

/*运行时零点，初值取自宏，可在零电流时用ADC_SetZero重新校准*/
volatile uint16_t ADC_CurrentZero[2] = {ADC_CURRENT_ZERO_LSB_L, ADC_CURRENT_ZERO_LSB_R};

/**
  * 函    数：电流采样ADC初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：必须在PWM_Init（即Motor_Init）之后调用，否则TIM3还没产生触发
  */
void ADC_CurrentInit(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1 | RCC_APB2Periph_GPIOA, ENABLE);	//开启ADC1和GPIOA的时钟
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);								//开启DMA1的时钟

	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;				//模拟输入，ADC专用模式
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);						//将PA2和PA3初始化为模拟输入

	/*ADC时钟：PCLK2/6 = 72MHz/6 = 12MHz，不超过ADC上限14MHz*/
	RCC_ADCCLKConfig(RCC_PCLK2_Div6);

	/*ADC初始化*/
	ADC_DeInit(ADC1);											//复位ADC1，把寄存器恢复为默认值
	ADC_InitTypeDef ADC_InitStructure;
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;			//独立模式，单独使用ADC1
	ADC_InitStructure.ADC_ScanConvMode = ENABLE;				//扫描模式，一次触发转换规则组内的多个通道
	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;			//单次转换，每次触发只转换一轮，由TIM3_TRGO决定节奏
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_T3_TRGO;	//外部触发源选TIM3的TRGO
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;		//数据右对齐
	ADC_InitStructure.ADC_NbrOfChannel = 2;						//规则组内有2个通道
	ADC_Init(ADC1, &ADC_InitStructure);

	/*规则组通道配置：采样时间7.5周期，单通道(7.5+12.5)=20周期，12MHz下约1.67us*/
	/*两通道合计约3.33us，相对50us的PWM周期余量充足*/
	ADC_RegularChannelConfig(ADC1, ADC_Channel_2, 1, ADC_SampleTime_7Cycles5);	//PA2，第1个转换
	ADC_RegularChannelConfig(ADC1, ADC_Channel_3, 2, ADC_SampleTime_7Cycles5);	//PA3，第2个转换

	/*DMA初始化：ADC1的DMA请求固定走DMA1通道1*/
	DMA_DeInit(DMA1_Channel1);
	DMA_InitTypeDef DMA_InitStructure;
	DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;	//外设地址为ADC1数据寄存器
	DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)ADC_Value;		//存储器地址为结果数组
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;				//方向：外设到存储器
	DMA_InitStructure.DMA_BufferSize = 2;							//传输2个半字，即两个通道
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;	//外设地址不自增
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;			//存储器地址自增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;	//外设数据宽度半字
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;			//存储器数据宽度半字
	DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;					//循环模式，每轮转换完自动重装
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;					//非存储器到存储器
	DMA_Init(DMA1_Channel1, &DMA_InitStructure);

	DMA_Cmd(DMA1_Channel1, ENABLE);						//使能DMA1通道1

	/*ADC使能与校准*/
	ADC_DMACmd(ADC1, ENABLE);							//开启ADC的DMA请求
	ADC_Cmd(ADC1, ENABLE);								//使能ADC1

	ADC_ResetCalibration(ADC1);							//开始复位校准
	while (ADC_GetResetCalibrationStatus(ADC1) == SET);	//等待复位校准结束
	ADC_StartCalibration(ADC1);							//开始校准
	while (ADC_GetCalibrationStatus(ADC1) == SET);		//等待校准结束

	/*F1的ADC必须单独把EXTTRIG位置1，外部触发才会生效，否则只认软件启动*/
	ADC_ExternalTrigConvCmd(ADC1, ENABLE);
}

/**
  * 函    数：读取指定通道的ADC原始值
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 返 回 值：最近一次转换的12位结果，0~4095
  */
uint16_t ADC_GetRaw(uint8_t Channel)
{
	return ADC_Value[Channel & 0x01];
}

/**
  * 函    数：原始值换算成相对运行时零点的LSB偏差，并统一两轮极性
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 参    数：Raw 该通道的12位原始值
  * 返 回 值：相对零点的偏差，单位LSB，正负号即电流方向
  * 说    明：右轮采样电阻的接法与左轮相反，这里减零点后再取相反数，
  *           使“正LSB”对两轮都表示同一转向，上层不必再各自处理符号
  */
int16_t ADC_RawToDeltaLSB(uint8_t Channel, uint16_t Raw)
{
	uint8_t Ch = Channel & 0x01;
	int32_t Delta = (int32_t)Raw - (int32_t)ADC_CurrentZero[Ch];	//相对零点的偏移量
	if (Ch == ADC_CURRENT_RIGHT) {Delta = -Delta;}					//右轮极性相反，减零点后取反
	return (int16_t)Delta;
}

/**
  * 函    数：原始值换算成电流值
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 参    数：Raw 该通道的12位原始值
  * 返 回 值：电流值，单位mA，已减零点并统一极性，量程±3300mA
  */
int16_t ADC_RawToCurrentmA(uint8_t Channel, uint16_t Raw)
{
	int32_t Delta = ADC_RawToDeltaLSB(Channel, Raw);					//已减零点、已统一极性
	return (int16_t)((Delta * ADC_CURRENT_MA_PER_LSB_X10000) / 10000);	//int32运算，最大±3300mA不会溢出
}

/**
  * 函    数：原始值换算成电流值
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 参    数：Raw 该通道的12位原始值
  * 返 回 值：电流值，单位A，供显示使用
  */
float ADC_RawToCurrentA(uint8_t Channel, uint16_t Raw)
{
	int32_t Delta = ADC_RawToDeltaLSB(Channel, Raw);
	return (float)Delta * (float)ADC_CURRENT_MA_PER_LSB_X10000 / 10000000.0f;	//LSB×1.6113mA再换成A
}

/**
  * 函    数：读取指定通道最新的电流值
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 返 回 值：电流值，单位mA，正负号表示方向，量程±3300mA
  * 注意事项：2048LSB为0A，每LSB为1.6113mA，2A对应1V偏移；右轮已取相反数
  */
int16_t ADC_GetCurrentmA(uint8_t Channel)
{
	return ADC_RawToCurrentmA(Channel, ADC_Value[Channel & 0x01]);
}

/**
  * 函    数：设置运行时零点
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 参    数：RawZero 零电流时测到的ADC原始值
  * 返 回 值：无
  * 说    明：用于零电流校准，之后ADC_GetCurrentmA即以该值为0A基准
  */
void ADC_SetZero(uint8_t Channel, uint16_t RawZero)
{
	ADC_CurrentZero[Channel & 0x01] = RawZero;
}

/**
  * 函    数：读取指定通道的电流值
  * 参    数：Channel 通道编号，0=左(PA2)，1=右(PA3)
  * 返 回 值：电流值，单位A，供OLED显示使用
  */
float ADC_GetCurrentA(uint8_t Channel)
{
	return ADC_GetCurrentmA(Channel) / 1000.0f;
}
