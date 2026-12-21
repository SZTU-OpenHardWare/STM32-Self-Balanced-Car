#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "SpeedLoop.h"					//用MAX_SPEED_RPM做上位机指令限幅
#include "Balance.h"					//用BAL_YAW_SPD_MAX做右摇杆的偏航角速度满量程
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

uint8_t Serial_RxData;		//最近收到的单个字节，供Serial_GetRxData查询（BlueSerial风格）

/*示波帧文本缓冲：存一帧"0100,0098,0120\r\n"，最长约19字节，SER_TX_LEN=64留余量*/
static uint8_t Serial_TxFrame[SER_TX_LEN];

/*发送进度：TxIdx<TxLen表示还有字节没写完，TXE中断按这个进度逐个往外搬
  不用DMA！DMA1只有一个控制器，ADC电流采样占用通道1（High优先级、20kHz循环），
  串口通道4被它长期压着，一旦卡在EN位，所有帧都会被"上一帧未发完"的判断丢光，
  表现就是发一帧之后彻底静默。9600下每字节1.04ms一个TXE中断，
  40Hz满帧约640次/秒，单次只搬一个字节，CPU开销可忽略*/
static volatile uint8_t Serial_TxLen;		//本帧总字节数
static volatile uint8_t Serial_TxIdx;		//已写入DR的字节数

/*接收格式一：效仿BlueSerial的状态机，'['开头、']'结尾，中间内容原样存进RxPacket
  RxFlag=1表示攒够一整包、等主循环取走。中断拼包用单独的 Serial_RxWork，
  所以新包可以继续收，不再被未取走的旧包挡住。
  摇杆包单独存到 Serial_JoyPacket，与 pid/slider 包彻底分流。*/
char Serial_RxPacket[SER_RX_PKT_LEN];
volatile uint8_t Serial_RxFlag;
static char Serial_RxWork[SER_RX_PKT_LEN];		//中断拼包缓冲
static volatile char Serial_JoyPacket[SER_RX_PKT_LEN];	//最新一包完整摇杆数据
static volatile uint8_t Serial_JoyFlag;			//1=有未取走的新摇杆包，可被新包覆盖
volatile uint16_t Serial_JoyRxCnt;				//ISR识别到的摇杆包计数（诊断接收用）

/*摇杆 0.1s 节拍：Tick 在 1ms 中断里累加，DueGet 供 main 每 0.1s 取一次*/
static uint16_t Serial_JoyDiv;
static volatile uint8_t Serial_JoyDue;

/*接收格式二：裸数字行，以'\r'或'\n'结尾，例如 "100\r\n"、"-250\n"
  两套缓冲分开，互不干扰：方括号包走RxPacket，方括号外面打进来的可打印字符
  一律按行收。这样手机App发的[joystick,...]和串口助手敲的100可以同时用*/
static char Serial_RxLine[SER_RX_PKT_LEN];
static volatile uint8_t Serial_LineFlag;		//1=攒够一行纯数字，等主循环取走

/*上位机指令保持计时：Serial_CmdTick在1ms中断里递减
  SER_CMD_TIMEOUT_MS=0时不启用（默认），指令一直保持，方便做阶跃和稳态测试
  改成非0（如500）就是失控保护：这么久没收到新指令，目标转速自动归0*/
static volatile uint16_t Serial_CmdTimer;
static volatile uint8_t Serial_CmdArmed;		//1=收到过串口指令，超时保护才需要动作

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  */
void Serial_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//开启USART1的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//将PA9引脚初始化为复用推挽输出
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//将PA10引脚初始化为上拉输入
	
	/*USART初始化*/
	USART_InitTypeDef USART_InitStructure;					//定义结构体变量
	USART_InitStructure.USART_BaudRate = SER_BAUD;			//波特率9600，8N1
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//硬件流控制，不需要
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	//模式，收发均开
	USART_InitStructure.USART_Parity = USART_Parity_No;     //奇偶校验，不需要
	USART_InitStructure.USART_StopBits = USART_StopBits_1;  //停止位，选择1位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;		//字长，选择8位
	USART_Init(USART1, &USART_InitStructure);               //将结构体变量交给USART_Init，配置USART1
	/*72MHz下9600的分频：72e6/(16×9600)=468.75，正好是468+12/16，BRR=0x1D4C，误差0%*/

	/*发送不用DMA：TXE中断逐字节搬，见Serial_SendScope
	  DMA1整块留给ADC电流采样（通道1，20kHz循环），两边彻底不共享*/
	
	/*中断输出配置*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);			//开启串口接收数据的中断
	
	/*NVIC中断分组*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);			//配置NVIC为分组2
	
	/*NVIC配置*/
	NVIC_InitTypeDef NVIC_InitStructure;					//定义结构体变量
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;       //选择配置NVIC的USART1线
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;         //指定NVIC线路使能
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;		//指定NVIC线路的抢占优先级为1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;      //指定NVIC线路的响应优先级为1
	NVIC_Init(&NVIC_InitStructure);                         //将结构体变量交给NVIC_Init，配置NVIC外设
	
	/*USART使能*/
	USART_Cmd(USART1, ENABLE);								//使能USART1，串口开始运行

	/*上电握手串：串口助手能看到这一行，说明PA9接线、COM口、波特率都对，
	  剩下的问题只在示波帧；看不到这一行就先去查接线/波特率/有没有真的把新固件烧进去
	  第二行给出两种指令格式，省得回头翻文档*/
	Serial_Printf("BOOT %d bps\r\n", (int)SER_BAUD);
	Serial_Printf("CMD: 100<CR> = 100rpm, or [joystick,0,100,0,0]\r\n");
}

/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	/*若有一帧示波数据正由TXE中断发送，先等它发完，避免两路数据交叠成乱码
	  带超时上限：万一中断侧卡住，也不能把主循环死在这里，
	  否则整机表现为"屏幕定住、什么都不响应"，比丢一个字节难查得多*/
	uint32_t Guard = 200000;
	while ((Serial_TxIdx < Serial_TxLen) && -- Guard);
	if (Guard == 0)													//超时就放弃剩下半帧
	{
		Serial_TxLen = 0;
		Serial_TxIdx = 0;
		USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
	}

	USART_SendData(USART1, Byte);		//将字节数据写入数据寄存器，写入后USART自动生成时序波形
	/*等待TXE也必须有上限：万一USART发送状态异常，主循环不能永远死等，
	  否则控制中断还在跑、车继续走，但OLED/按键/串口全部停住，和本次现象一样*/
	{
		uint32_t GuardTx = 200000;
		while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET &&
		       -- GuardTx);
	}
	/*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
}

/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		//遍历数组
	{
		Serial_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
	{
		Serial_SendByte(String[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：次方函数（内部使用）
  * 返 回 值：返回值等于X的Y次方
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;	//设置结果初值为1
	while (Y --)			//执行Y次
	{
		Result *= X;		//将X累乘到结果
	}
	return Result;
}

/**
  * 函    数：串口发送数字
  * 参    数：Number 要发送的数字，范围：0~4294967295
  * 参    数：Length 要发送数字的长度，范围：0~10
  * 返 回 值：无
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)		//根据数字长度遍历数字的每一位
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');	//依次调用Serial_SendByte发送每位数字
	}
}

/**
  * 函    数：把一个整数按"%04.0f"的样子写进缓冲区（内部使用）
  * 参    数：p 写入位置；Value 待写整数，范围±30000
  * 返 回 值：写完后的下一个位置
  * 说    明：倒立摆那边是 sprintf("%04.0f")，定宽4、前面补零、负数符号占一位：
  *           100 -> "0100"，-5 -> "-005"，1200 -> "1200"，-1200 -> "-1200"
  *           （宽度4是下限，超过4位就自然变宽，与printf一致）
  *           不用sprintf的原因：每一拍都要格式化2个数，软浮点很慢；
  *           而且它和主循环OLED_Printf共用同一套printf内部状态，互相打断会错乱
  */
static uint8_t *Serial_PutFixed4(uint8_t *p, int32_t Value)
{
	char Tmp[7];
	uint8_t n = 0;
	uint8_t Wid;
	uint32_t u;

	if (Value < 0)					//补负号，取绝对值（先转uint32，避免-32768取反溢出）
	{
		*p ++ = '-';
		u = (uint32_t)(-Value);
		Wid = 1;					//符号已占一位，数字只需补到总宽4
	}
	else
	{
		u = (uint32_t)Value;
		Wid = 0;
	}

	do								//从低位到高位依次取数字
	{
		Tmp[n ++] = (char)('0' + u % 10);
		u /= 10;
	} while (u);

	Wid += n;
	while (Wid < 4)					//%04.0f 的前导零
	{
		*p ++ = '0';
		Wid ++;
	}
	while (n)						//倒序写出
	{
		*p ++ = Tmp[-- n];
	}
	return p;
}

/**
  * 函    数：发送一帧示波数据（帧格式照"1-平衡车程序框架"的 [plot,...] 约定）
  * 参    数：Target  目标转速，单位rpm，int16定点数，1LSB=1rpm
  * 参    数：Speed   实际转速，单位rpm，int16定点数，1LSB=1rpm
  * 返 回 值：1=本帧已启动发送，0=上一帧还没发完、本帧被丢弃
  * 说    明：帧形如 [plot,0100,0098]
  *           同样以 '[' 起头、'plot' 打标签、']' 结尾，列间逗号分隔，
  *           行尾不带 \r\n——分帧靠结尾的 ']'，不靠换行
  *           两列依次是：目标转速、实际转速（rpm）
  *           帧长16字节（6字节前缀 + 两列 + 1字节结尾），9600下线上16.67ms，
  *           25ms节拍占66.7%，余量8.3ms
  *           发送由TXE中断逐字节完成，本函数只负责拼帧并把进度置0，
  *           立刻返回，不阻塞控制循环
  */
uint8_t Serial_SendScope(int16_t Target, int16_t Speed)
{
	uint8_t *p;
	uint8_t Len;

	if (Serial_TxIdx < Serial_TxLen)	{return 0;}		//上一帧还在发，丢掉本帧

	/*手工拼帧：前缀[plot, + 两列定宽4位 + 结尾]，16字节，缓冲64字节不会溢出*/
	p = Serial_TxFrame;
	*p ++ = '[';										//帧头：参考工程用方括号包住，
	*p ++ = 'p';										//上位机靠它识别这是波形数据
	*p ++ = 'l';
	*p ++ = 'o';
	*p ++ = 't';
	*p ++ = ',';
	p = Serial_PutFixed4(p, Target);					//第一列：目标转速 rpm
	*p ++ = ',';
	p = Serial_PutFixed4(p, Speed);						//第二列：实际转速 rpm
	*p ++ = ']';										//帧尾：不带\r\n，靠']'分帧
	Len = (uint8_t)(p - Serial_TxFrame);

	/*先置进度再置长度：反过来会在两者不一致的瞬间让中断发出多余的字节*/
	Serial_TxIdx = 0;
	Serial_TxLen = Len;
	USART_ITConfig(USART1, USART_IT_TXE, ENABLE);			//开TXE中断，中断里立刻开始送第一个字节
	return 1;
}

/**
  * 函    数：从字符串里解析一个十进制整数（内部使用）
  * 参    数：s 待解析字符串；Out 解析结果
  * 返 回 值：解析结束后的下一个字符位置，没找到数字则返回0
  */
static char *Serial_ParseInt(char *s, int32_t *Out)
{
	int32_t Value = 0;
	int8_t Sign = 1;
	uint8_t Any = 0;

	while (*s == ' ' || *s == '\t')	{s ++;}				//跳过前导空白
	if (*s == '-')					{Sign = -1; s ++;}		//负号
	else if (*s == '+')				{s ++;}					//正号，可省
	while (*s >= '0' && *s <= '9')							//逐位累加
	{
		if (Value < 100000)									//超过10万就不再累加，防止超长数字撑爆int32
		{
			Value = Value * 10 + (*s - '0');
		}
		s ++;
		Any = 1;
	}
	if (!Any)	{return 0;}									//一个数字都没有，判为非法
	if (Value > 30000)	{Value = 30000;}					//先夹一次，后面的限幅会再收到±MAX_SPEED_RPM
	*Out = Value * Sign;
	return s;
}

/**
  * 函    数：解析蓝牙摇杆包，取出前后速度与左右转向
  * 参    数：SpdRef  解析出的目标转速，单位rpm，两轮通用
  * 参    数：YawRef 解析出的目标偏航角速度，单位0.1°/s（右转为正）；传 0 表示不需要
  * 返 回 值：1表示收到摇杆包并已写入，0表示没有摇杆包（或标签不是joystick）
  * 说    明：包格式照搬05-转向环工程：[joystick,LH,LV,RH,RV]
  *           左摇杆 LV 做前后速度，±100 线性映射到 ±MAX_SPEED_RPM；
  *           右摇杆 RH 做转向，±100 线性映射到 ±BAL_YAW_SPD_MAX（120.0°/s）。
  *           LH（左摇杆左右）、RV（右摇杆上下）本工程不用。
  *           两路都做回中死区，绝对值<JOY_DEADZONE 视为回中
  */
uint8_t Serial_GetJoystick(int16_t *SpdRef, int16_t *YawRef)
{
	char Line[SER_RX_PKT_LEN];
	char *Tag, *p;
	int32_t LV, RH;
	uint8_t i;

	if (!Serial_JoyFlag)	{return 0;}			//中断还没攒够一整包摇杆数据

	/*先整包拷出来再解析：中断随时可能写新包，拷贝期间关中断，
	  40字节只需几十个周期，不会影响电流环*/
	__disable_irq();
	for (i = 0; i < SER_RX_PKT_LEN; i ++)	{Line[i] = Serial_JoyPacket[i];}
	Line[SER_RX_PKT_LEN - 1] = '\0';
	Serial_JoyFlag = 0;
	__enable_irq();

	Tag = strtok(Line, ",");				//第一段是标签
	if (Tag == NULL)						{return 0;}
	if (strcmp(Tag, "joystick") != 0)		{return 0;}		//正常不会出现；保险起见仍判标签

	if (strtok(NULL, ",") == NULL)			{return 0;}		//跳过LH
	p = strtok(NULL, ",");									//取LV
	if (p == NULL)							{return 0;}
	if (!Serial_ParseInt(p, &LV))			{return 0;}		//一个数字都没有，判为非法

	if (LV >  100)	{LV =  100;}							//摇杆量程±100
	if (LV < -100)	{LV = -100;}
	if (LV > -JOY_DEADZONE && LV < JOY_DEADZONE)	{LV = 0;}	//回中死区，防止松手后爬行

	*SpdRef = (int16_t)(LV * MAX_SPEED_RPM / 100);			//±100 → ±MAX_SPEED_RPM，纯整数运算

	/*第四段 RH：右摇杆左右 → 目标偏航角速度。第五段 RV 不取，
	  所以缺 RH/RV 的下发格式（只有三段）也能用，转向当回中*/
	if (YawRef != 0)
	{
		*YawRef = 0;
		p = strtok(NULL, ",");
		if (p != NULL && Serial_ParseInt(p, &RH))
		{
			if (RH >  100)	{RH =  100;}
			if (RH < -100)	{RH = -100;}
			if (RH > -JOY_DEADZONE && RH < JOY_DEADZONE)	{RH = 0;}	//同样做死区
			*YawRef = (int16_t)(RH * BAL_YAW_SPD_MAX / 100);		//±100 → ±BAL_YAW_SPD_MAX
		}
	}

	Serial_CmdTimer = SER_CMD_TIMEOUT_MS;					//刷新保持计时（超时保护关闭时不起作用）
	Serial_CmdArmed = 1;
	return 1;
}

/**
  * 函    数：解析在线调参包 [pid,名称,数值]
  * 参    数：Name    输出缓冲，存放名称（"akp"/"rkp"/"vkp"/"vki"）
  * 参    数：NameLen 缓冲长度，至少 4
  * 参    数：Val     输出数值，Q1000（物理值×1000）
  * 返 回 值：1=收到调参包且解析成功，0=没有调参包或格式非法
  * 说    明：数值用整数，不走 atof——控制环是纯定点的，调参也没必要引入浮点；
  *           包格式与参考工程 BlueSerial 的 [slider,AngleKp,3.5] 同一思路，
  *           只是这里把"物理值"换成"物理值×1000"，整数传输、无精度损失。
  *           注意：摇杆包已经单独分流到 Serial_JoyPacket；本函数只认
  *           pid/slider，其它标签直接丢弃，不再需要担心吃掉摇杆包。
  */
uint8_t Serial_GetPidCmd(char *Name, uint8_t NameLen, int32_t *Val)
{
	char Line[SER_RX_PKT_LEN];
	char *Tag, *p;
	uint8_t i;
	int32_t v;

	if (!Serial_RxFlag)						{return 0;}

	/*整包拷出来再解析：中断随时可能写新包，拷贝期间关中断，40字节几十个周期*/
	__disable_irq();
	for (i = 0; i < SER_RX_PKT_LEN; i ++)	{Line[i] = Serial_RxPacket[i];}
	Line[SER_RX_PKT_LEN - 1] = '\0';
	Serial_RxFlag = 0;										//拷贝完就清零，避免解析期间新包到达时被误清
	__enable_irq();

	Tag = strtok(Line, ",");
	if (Tag == NULL)						{return 0;}
	/*两种标签都放行：pid 是本项目原有的 [pid,akp,1213]，
	  slider 是参考工程上位机滑块的 [slider,BalKp,11]，
	  两者的"名称,数值"部分格式完全相同，所以只需认标签、不必分别解析*/
	if (strcmp(Tag, "pid") != 0 && strcmp(Tag, "slider") != 0)
	{
		/*摇杆包已单独走 Serial_JoyPacket；其它标签（key/未知）直接丢弃，
		  否则 Serial_RxFlag 一直为 1，主循环每拍都会重复解析同一包*/
		return 0;
	}
	p = strtok(NULL, ",");									//名称
	if (p == NULL)							{return 0;}
	for (i = 0; i < NameLen - 1 && p[i] != '\0'; i ++)	{Name[i] = p[i];}
	Name[i] = '\0';

	p = strtok(NULL, ",");									//数值
	if (p == NULL)							{return 0;}
	if (!Serial_ParseInt(p, &v))			{return 0;}

	*Val = v;
	return 1;
}

/**
  * 函    数：解析裸数字指令，直接当目标转速用（格式二）
  * 参    数：SpdRef 解析出的目标转速，单位rpm
  * 返 回 值：1=收到一条合法指令并已写入，0=没有新指令或格式非法
  * 说    明：行的定义是"可打印字符 + '\r'或'\n'"，串口助手勾"发送新行"即满足
  *           合法："100"  "-250"  " +50 "（前后空白忽略，中间不能有别的字符）
  *           非法："100,200"（多列）  "abc"（无数字）  "10x"（数字后面还有东西）
  *           与格式一的区别：这里发多少就是多少rpm，不乘9、不减死区，
  *           分辨率1rpm；格式一是±100百分比，分辨率9rpm且|LV|<5直接归零
  */
uint8_t Serial_GetRpm(int16_t *SpdRef)
{
	char Line[SER_RX_PKT_LEN];
	char *p;
	int32_t V;
	uint8_t i;

	if (!Serial_LineFlag)	{return 0;}			//还没收到完整一行

	/*先整行拷出来再解析，拷贝期间关中断，40字节几十个周期*/
	__disable_irq();
	for (i = 0; i < SER_RX_PKT_LEN; i ++)	{Line[i] = Serial_RxLine[i];}
	Line[SER_RX_PKT_LEN - 1] = '\0';
	Serial_LineFlag = 0;
	__enable_irq();

	p = Serial_ParseInt(Line, &V);				//解析一个十进制整数
	if (p == 0)									{return 0;}		//一个数字都没有

	while (*p == ' ' || *p == '\t')	{p ++;}						//跳过尾部空白
	if (*p != '\0')								{return 0;}		//数字后面还有别的东西，判非法

	if (V >  MAX_SPEED_RPM)	{V =  MAX_SPEED_RPM;}				//限幅到±MAX_SPEED_RPM
	if (V < -MAX_SPEED_RPM)	{V = -MAX_SPEED_RPM;}
	*SpdRef = (int16_t)V;						//1LSB=1rpm，不需要再换算
	Serial_CmdTimer = SER_CMD_TIMEOUT_MS;		//刷新保持计时
	Serial_CmdArmed = 1;
	return 1;
}

/**
  * 函    数：上位机指令保持计时，1ms调一次（放在TIM1的1ms中断里）
  * 参    数：无
  * 返 回 值：无
  * 说    明：SER_CMD_TIMEOUT_MS=0时不做事，整个函数被编译器优化成空
  */
void Serial_CmdTick(void)
{
#if (SER_CMD_TIMEOUT_MS > 0)					//关闭时整个函数体编译为空，不产生代码
	if (Serial_CmdTimer)						{Serial_CmdTimer --;}
#endif
}

/**
  * 函    数：查询上位机指令是否已超时（只在上位机接管时才有意义）
  * 参    数：无
  * 返 回 值：1=超时需要把目标转速归0，0=不需要
  * 说    明：默认SER_CMD_TIMEOUT_MS=0，永远返回0，指令一直保持
  *           改成500就变成：500ms没有新指令，主循环把两轮目标转速清零
  */
uint8_t Serial_CmdExpired(void)
{
#if (SER_CMD_TIMEOUT_MS > 0)
	if (!Serial_CmdArmed)						{return 0;}		//从没收到过指令，别去清按键给的值
	return (Serial_CmdTimer == 0) ? 1 : 0;
#else
	return 0;													//未启用，永远不超时
#endif
}

/**
  * 函    数：退出上位机接管状态（按键改速时调用）
  * 参    数：无
  * 返 回 值：无
  * 说    明：目的是让超时保护不再把按键设定的转速清零
  */
void Serial_CmdRelease(void)
{
	Serial_CmdArmed = 0;
}

/**
  * 函    数：摇杆接收节拍，1ms 调一次（放在 TIM1 的 1ms 中断里）
  * 参    数：无
  * 返 回 值：无
  * 说    明：每 SER_JOY_PERIOD_MS=100ms 置一次 Serial_JoyDue，
  *           main 的中断外代码用 Serial_JoyDueGet() 取走，固定 0.1s 处理一包。
  */
void Serial_JoyTick(void)
{
	Serial_JoyDiv ++;
	if (Serial_JoyDiv >= SER_JOY_PERIOD_MS)
	{
		Serial_JoyDiv = 0;
		Serial_JoyDue = 1;
	}
}

/**
  * 函    数：查询是否到 0.1s 摇杆处理时刻
  * 参    数：无
  * 返 回 值：1=到点（并自动清标志），0=未到点
  */
uint8_t Serial_JoyDueGet(void)
{
	if (Serial_JoyDue)
	{
		Serial_JoyDue = 0;
		return 1;
	}
	return 0;
}

/**
  * 函    数：使用printf需要重定向的底层函数
  * 参    数：保持原始格式即可，无需变动
  * 返 回 值：保持原始格式即可，无需变动
  */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);			//将printf的底层重定向到自己的发送字节函数
	return ch;
}

/**
  * 函    数：自己封装的prinf函数
  * 参    数：format 格式化字符串
  * 参    数：... 可变的参数列表
  * 返 回 值：无
  */
void Serial_Printf(char *format, ...)
{
	char String[100];				//定义字符数组
	va_list arg;					//定义可变参数列表数据类型的变量arg
	va_start(arg, format);			//从format开始，接收参数列表到arg变量
	vsprintf(String, format, arg);	//使用vsprintf打印格式化字符串和参数列表到字符数组中
	va_end(arg);					//结束变量arg
	Serial_SendString(String);		//串口发送字符数组（字符串）
}

/**
  * 函    数：获取串口接收标志位
  * 参    数：无
  * 返 回 值：串口接收标志位，范围：0~1，接收到数据后，标志位置1，读取后标志位自动清零
  */
uint8_t Serial_GetRxFlag(void)
{
	if (Serial_RxFlag == 1)			//如果标志位为1
	{
		Serial_RxFlag = 0;
		return 1;					//则返回1，并自动清零标志位
	}
	return 0;						//如果标志位为0，则返回0
}

/**
  * 函    数：获取串口接收的数据
  * 参    数：无
  * 返 回 值：接收的数据，范围：0~255
  */
uint8_t Serial_GetRxData(void)
{
	return Serial_RxData;			//返回接收的数据变量
}

/* 判断刚收完的包是不是摇杆包；不调用 strcmp，避免在 UART 中断里做长比较 */
static uint8_t Serial_PacketIsJoystick(const char *s)
{
	const char *t = "joystick,";

	while (*t != '\0')
	{
		if (*s != *t)	{return 0;}
		s ++;
		t ++;
	}
	return 1;
}

/**
  * 函    数：USART1中断函数
  * 参    数：无
  * 返 回 值：无
  * 注意事项：此函数为中断函数，无需调用，中断触发后自动执行
  *           函数名为预留的指定名称，可以从启动文件复制
  *           请确保函数名正确，不能有任何差异，否则中断函数将不能进入
  */
void USART1_IRQHandler(void)
{
	static uint8_t RxState = 0;			//0=等包头/收行，1=收方括号包内数据
	static uint8_t pRxPacket = 0;		//包内写指针
	static uint8_t pRxLine = 0;			//行缓冲写指针
	uint8_t i;

	/*发送：DR空就搬下一个字节，搬到帧尾就关TXE中断（否则会一直空转占CPU）
	  9600下每个字节1.04ms一次，一次只搬一个字节，CPU开销可忽略*/
	if (USART_GetITStatus(USART1, USART_IT_TXE) == SET)
	{
		if (Serial_TxIdx < Serial_TxLen)
		{
			USART_SendData(USART1, Serial_TxFrame[Serial_TxIdx ++]);
		}
		else
		{
			USART_ITConfig(USART1, USART_IT_TXE, DISABLE);		//一帧传完，停掉发送中断
		}
	}

	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)		//判断是否是USART1的接收事件触发的中断
	{
		uint8_t ch = USART_ReceiveData(USART1);					//读取数据寄存器，存放在接收的数据变量
		Serial_RxData = ch;

		/*两套状态机共用RxState：RxState==0时既可能是"等'['"也可能是"正在收一行裸数字"，
		  遇到'['就转去收包，遇到'\r'/'\n'就把攒到的行提交
		  优先级：'['高于行首，所以[joystick,...]包尾后面跟着的\r\n不会被误判成空行*/
		if (RxState == 0)
		{
			if (ch == '[')									//新包总可以开始收；旧包未取走时由新包覆盖
			{
				RxState = 1;									//进入收包状态
				pRxPacket = 0;									//写指针归零
				pRxLine = 0;									//包开始了，丢掉之前没结尾的半行
			}
			else if (ch == '\r' || ch == '\n')					//行结束（串口助手勾"发送新行"）
			{
				if (pRxLine > 0 && Serial_LineFlag == 0)		//非空行且主循环已取走上一行
				{
					Serial_RxLine[pRxLine] = '\0';
					Serial_LineFlag = 1;
				}
				pRxLine = 0;
			}
			else if (ch >= 0x20 && ch <= 0x7E)					//可打印字符，按行攒起来
			{
				if (pRxLine < SER_RX_PKT_LEN - 1)				//留1字节给结束符
				{
					Serial_RxLine[pRxLine ++] = (char)ch;
				}
				else											//超长行整行丢弃，等下一个行尾重新对齐
				{
					pRxLine = 0;
				}
			}
			/*其它控制字符（0x00、0xFF之类乱码）直接忽略*/
		}
		else
		{
			if (ch == ']')										//收到包尾
			{
				RxState = 0;									//状态归0，等下一个包头
				Serial_RxWork[pRxPacket] = '\0';				//补字符串结束符

				/* 摇杆单独存最新一包，避免主循环没来得及取时把后续摇杆包挡掉 */
				if (Serial_PacketIsJoystick(Serial_RxWork))
				{
					for (i = 0; i < SER_RX_PKT_LEN; i ++)
					{
						Serial_JoyPacket[i] = Serial_RxWork[i];
					}
					Serial_JoyFlag = 1;
					Serial_JoyRxCnt ++;
				}
				else
				{
					for (i = 0; i < SER_RX_PKT_LEN; i ++)
					{
						Serial_RxPacket[i] = Serial_RxWork[i];
					}
					Serial_RxFlag = 1;
				}
			}
			else if (ch == '[')									//包内又出现包头：上一包残了，立即重新对齐
			{
				pRxPacket = 0;									//丢弃残包，等待新的 joystick 内容
			}
			else if (pRxPacket < SER_RX_PKT_LEN - 1)			//留1字节给结束符
			{
				Serial_RxWork[pRxPacket ++] = (char)ch;			//存包内数据
			}
			else												//超长包整包丢弃，等下一个'['重新对齐
			{
				RxState = 0;
				pRxPacket = 0;
				pRxLine = 0;
			}
		}

		USART_ClearITPendingBit(USART1, USART_IT_RXNE);			//清除USART1的RXNE标志位
																//读取数据寄存器会自动清除此标志位
																//如果已经读取了数据寄存器，也可以不执行此代码
	}
}
