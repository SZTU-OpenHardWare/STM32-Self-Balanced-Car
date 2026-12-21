#include "stm32f10x.h"                  // Device header
#include "LSM6DS3.h"
#include "MySPI.h"
#include "Delay.h"

/*全局变量，用于存储初始化时读到的器件ID*/
uint8_t LSM6DS3_WhoAmI;

/**
  * 函    数：LSM6DS3的附加引脚初始化（INT1、SCx）
  * 参    数：无
  * 返 回 值：无
  * 引脚说明：INT1-PB0  SCx-PB1
  * 注意事项：手册Table 2指出，Mode 1下SDx/SCx两个引脚必须接VDDIO或GND，
  *           本板把SCx接到了PB1，故把PB1输出低电平等效为接地；
  *           若板上SCx已直接接地，PB1输出低也不冲突
  */
static void LSM6DS3_PinInit(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*PB0、PB1在同一个端口，GPIOB时钟已在MySPI_Init中开启，此处重复开启无副作用*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	/*PB1（SCx）：配为推挽输出并输出低电平*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);			//将PB1初始化为推挽输出
	GPIO_ResetBits(GPIOB, GPIO_Pin_1);				//输出低电平
	
	/*PB0（INT1）：本阶段不使用中断，配为浮空输入，后续接EXTI时再改*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
	GPIO_Init(GPIOB, &GPIO_InitStructure);			//将PB0初始化为浮空输入
}

/**
  * 函    数：读取一个寄存器
  * 参    数：RegAddress 寄存器地址（0x00~0x7F）
  * 返 回 值：读到的寄存器数据
  * 注意事项：手册6.2节规定，首字节bit7为读写位（1读0写），bit6:0为寄存器地址
  */
uint8_t LSM6DS3_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;
	
	MySPI_Start();									//拉低CS，开始通信
	MySPI_SwapByte(RegAddress | 0x80);				//发送首字节：bit7置1表示读
	Data = MySPI_SwapByte(0xFF);					//发送哑元，同时收回数据
	MySPI_Stop();									//拉高CS，结束通信
	
	return Data;
}

/**
  * 函    数：写入一个寄存器
  * 参    数：RegAddress 寄存器地址（0x00~0x7F）
  * 参    数：Data 要写入的数据
  * 返 回 值：无
  */
void LSM6DS3_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	MySPI_Start();									//拉低CS，开始通信
	MySPI_SwapByte(RegAddress & 0x7F);				//发送首字节：bit7清0表示写
	MySPI_SwapByte(Data);							//发送要写入的数据
	MySPI_Stop();									//拉高CS，结束通信
}

/**
  * 函    数：连续读取多个寄存器
  * 参    数：RegAddress 起始寄存器地址
  * 参    数：DataArray 存放读出数据的数组
  * 参    数：Count 读取字节数
  * 返 回 值：无
  * 注意事项：CTRL3_C的IF_INC位为1时，地址每读一个字节自动递增
  */
void LSM6DS3_ReadRegs(uint8_t RegAddress, uint8_t *DataArray, uint8_t Count)
{
	uint8_t i;
	
	MySPI_Start();									//拉低CS，开始通信
	MySPI_SwapByte(RegAddress | 0x80);				//发送起始地址，bit7置1表示读
	for (i = 0; i < Count; i ++)
	{
		DataArray[i] = MySPI_SwapByte(0xFF);		//连续发送哑元，依次收回各字节
	}
	MySPI_Stop();									//拉高CS，结束通信
}

/**
  * 函    数：LSM6DS3初始化
  * 参    数：无
  * 返 回 值：1表示初始化成功（ID校验通过），0表示失败
  */
uint8_t LSM6DS3_Init(void)
{
	uint8_t i;
	
	/*引脚初始化*/
	MySPI_Init();			//SPI初始化，含CS/SCK/MISO/MOSI引脚
	LSM6DS3_PinInit();		//INT1、SCx引脚初始化
	
	Delay_ms(100);			//上电稳定等待，保守取值，保证芯片内部启动完成
	
	/*器件ID校验*/
	LSM6DS3_WhoAmI = LSM6DS3_ReadReg(LSM6DS3_REG_WHO_AM_I);
	if (LSM6DS3_WhoAmI != LSM6DS3_ID)		//读到的ID不是69h，说明接线、片选或SPI模式有问题
	{
		return 0;
	}
	
	/*软件复位，清掉上一次运行残留的配置*/
	LSM6DS3_WriteReg(LSM6DS3_REG_CTRL3_C, LSM6DS3_CTRL3_SW_RESET);
	for (i = 0; i < 20; i ++)				//等待SW_RESET位被硬件自动清零，即内部启动完成
	{
		if ((LSM6DS3_ReadReg(LSM6DS3_REG_CTRL3_C) & LSM6DS3_CTRL3_SW_RESET) == 0)
		{
			break;
		}
		Delay_ms(1);
	}
	
	/*通用配置：BDU置1防止三轴数据被撕裂，IF_INC置1支持连续读，SIM保持0即4线SPI*/
	LSM6DS3_WriteReg(LSM6DS3_REG_CTRL3_C, LSM6DS3_CTRL3_BDU | LSM6DS3_CTRL3_IF_INC);
	
	/*加速度：3.33kHz，±2g*/
	/*IMU按2kHz读取，ODR必须高于读取频率，否则相邻两次会拿到同一份旧数据，
	  低通也只是在重复值上空转；取3.33kHz留出余量*/
	LSM6DS3_WriteReg(LSM6DS3_REG_CTRL1_XL, LSM6DS3_ODR_3_33KHZ | LSM6DS3_XL_FS_2G);
	
	/*陀螺：1.66kHz，±245dps；3.33/6.66kHz 只有加速度计支持
	  陀螺写 3.33kHz 会卡在 ±8192（14 位），不是 16 位满量程*/
	LSM6DS3_WriteReg(LSM6DS3_REG_CTRL2_G, LSM6DS3_ODR_1_66KHZ | LSM6DS3_G_FS_245DPS);
	
	return 1;
}

/**
  * 函    数：读取加速度三轴原始值
  * 参    数：X、Y、Z 用于返回三轴数据的指针
  * 返 回 值：无
  * 注意事项：一次连续读6个字节，配合BDU保证三轴数据来自同一次采样
  */
void LSM6DS3_GetAccRaw(int16_t *X, int16_t *Y, int16_t *Z)
{
	uint8_t DataArray[6];
	
	LSM6DS3_ReadRegs(LSM6DS3_REG_OUTX_L_XL, DataArray, 6);
	
	/*数据为16位二进制补码，BLE位默认为0，即低字节在前*/
	*X = (int16_t)((DataArray[1] << 8) | DataArray[0]);
	*Y = (int16_t)((DataArray[3] << 8) | DataArray[2]);
	*Z = (int16_t)((DataArray[5] << 8) | DataArray[4]);
}

/**
  * 函    数：读取陀螺三轴原始值
  * 参    数：X、Y、Z 用于返回三轴数据的指针
  * 返 回 值：无
  */
void LSM6DS3_GetGyroRaw(int16_t *X, int16_t *Y, int16_t *Z)
{
	uint8_t DataArray[6];
	
	LSM6DS3_ReadRegs(LSM6DS3_REG_OUTX_L_G, DataArray, 6);
	
	*X = (int16_t)((DataArray[1] << 8) | DataArray[0]);
	*Y = (int16_t)((DataArray[3] << 8) | DataArray[2]);
	*Z = (int16_t)((DataArray[5] << 8) | DataArray[4]);
}

/**
  * 函    数：一次读出陀螺和加速度的全部六轴数据
  * 参    数：Acc 加速度三轴结果指针
  * 参    数：Gyro 陀螺三轴结果指针
  * 返 回 值：无
  * 注意事项：从0x22起连续读12字节，0x22~0x27是陀螺XYZ，0x28~0x2D是加速度XYZ
  *           一次片选读完，配合BDU可保证六轴来自同一次采样，且比分开读两次省一半片选开销
  *           9MHz下13字节约11.6us
  *           指针加volatile，是为了ISR里写入、主循环里读取时不被编译器优化掉
  */
void LSM6DS3_ReadAxes(volatile int16_t *Acc, volatile int16_t *Gyro)
{
	uint8_t DataArray[12];
	
	LSM6DS3_ReadRegs(LSM6DS3_REG_OUTX_L_G, DataArray, 12);		//一次突发读12字节
	
	/*数据为16位二进制补码，BLE位默认为0，即低字节在前*/
	Gyro[0] = (int16_t)((DataArray[1] << 8) | DataArray[0]);
	Gyro[1] = (int16_t)((DataArray[3] << 8) | DataArray[2]);
	Gyro[2] = (int16_t)((DataArray[5] << 8) | DataArray[4]);
	Acc[0]  = (int16_t)((DataArray[7] << 8) | DataArray[6]);
	Acc[1]  = (int16_t)((DataArray[9] << 8) | DataArray[8]);
	Acc[2]  = (int16_t)((DataArray[11] << 8) | DataArray[10]);
}

/**
  * 函    数：加速度原始值换算为重力加速度g
  * 参    数：Raw 原始值
  * 返 回 值：换算结果，单位g
  */
float LSM6DS3_AccToG(int16_t Raw)
{
	return Raw * LSM6DS3_XL_SENS_MG / 1000.0f;		//灵敏度单位为mg/LSB，除以1000换算为g
}

/**
  * 函    数：陀螺原始值换算为角速度dps
  * 参    数：Raw 原始值
  * 返 回 值：换算结果，单位度每秒
  */
float LSM6DS3_GyroToDPS(int16_t Raw)
{
	return Raw * LSM6DS3_G_SENS_MDPS / 1000.0f;		//灵敏度单位为mdps/LSB，除以1000换算为dps
}
