#include "stm32f10x.h"                  // Device header

/**
  * 函    数：SPI初始化（硬件SPI1重映射，软件NSS）
  * 参    数：无
  * 返 回 值：无
  * 引脚说明：CS-PA15  SCK-PB3  MISO-PB4  MOSI-PB5
  * 注意事项：1. PA15、PB3、PB4 复位后默认为JTAG功能引脚（JTDI/JTDO/NJTRST），
  *             必须先关闭JTAG（保留SWD）才能当作GPIO/SPI使用
  *           2. PB3、PB4、PB5 是SPI1重映射后的引脚，不重映射时SPI1默认在PA5/PA6/PA7
  *           3. LSM6DS3的SPI时钟上限为10MHz，此处72MHz/8=9MHz，满足时序要求
  */
void MySPI_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟，用于PA15（CS）
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);	//开启GPIOB的时钟，用于PB3/PB4/PB5
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);	//开启AFIO的时钟，引脚重映射必须开启
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);	//开启SPI1的时钟
	
	/*引脚重映射*/
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);	//关闭JTAG，保留SWD调试，释放PA15/PB3/PB4
	GPIO_PinRemapConfig(GPIO_Remap_SPI1, ENABLE);				//SPI1重映射到PB3/PB4/PB5
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;			//PA15（CS）配为推挽输出，由软件手动控制
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);						//将PA15初始化为推挽输出
	GPIO_SetBits(GPIOA, GPIO_Pin_15);							//CS默认置高，即SPI空闲状态
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;			//PB3、PB5（SCK、MOSI）配为复用推挽输出
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_5;
	GPIO_Init(GPIOB, &GPIO_InitStructure);						//将PB3和PB5初始化为复用推挽输出
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;		//PB4（MISO）配为浮空输入
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
	GPIO_Init(GPIOB, &GPIO_InitStructure);						//将PB4初始化为浮空输入
	
	/*SPI初始化*/
	SPI_InitTypeDef SPI_InitStructure;							//定义结构体变量
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;				//模式：主机模式（同时置SSI=1，配合软件NSS避免模式错误）
	SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;	//方向：双线全双工
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;			//数据宽度：8位
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_High;				//时钟极性：空闲为高电平
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;				//时钟相位：第二个边沿采样，即SPI模式3
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;					//NSS：软件控制，CS引脚手动操作
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;	//分频：72MHz/8=9MHz
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;			//高位先行
	SPI_InitStructure.SPI_CRCPolynomial = 7;					//CRC多项式，不启用CRC时此值无效
	SPI_Init(SPI1, &SPI_InitStructure);							//将结构体变量交给SPI_Init
	
	/*SPI使能*/
	SPI_Cmd(SPI1, ENABLE);										//使能SPI1，开始运行
}

/**
  * 函    数：SPI起始（拉低CS，开始一次通信）
  * 参    数：无
  * 返 回 值：无
  */
void MySPI_Start(void)
{
	GPIO_ResetBits(GPIOA, GPIO_Pin_15);		//CS置低，选中从机，开始传输
}

/**
  * 函    数：SPI终止（拉高CS，结束一次通信）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：拉高CS前必须等待BSY标志清零，否则最后一位可能被提前截断
  */
void MySPI_Stop(void)
{
	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) == SET);	//等待总线空闲，即最后一位发送完成
	GPIO_SetBits(GPIOA, GPIO_Pin_15);		//CS置高，释放从机，结束传输
}

/**
  * 函    数：SPI交换一个字节（发送一个字节，同时接收一个字节）
  * 参    数：ByteSend 要发送的字节
  * 返 回 值：接收到的字节
  */
uint8_t MySPI_SwapByte(uint8_t ByteSend)
{
	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);	//等待发送缓冲区空
	SPI_I2S_SendData(SPI1, ByteSend);								//写入要发送的数据
	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);	//等待接收缓冲区非空
	return SPI_I2S_ReceiveData(SPI1);								//读取并返回接收到的数据
}
