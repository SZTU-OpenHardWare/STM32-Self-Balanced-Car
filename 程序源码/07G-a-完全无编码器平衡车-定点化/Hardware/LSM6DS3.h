#ifndef __LSM6DS3_H
#define __LSM6DS3_H

/*WHO_AM_I寄存器固定值（手册9.11：固定为69h）*/
#define LSM6DS3_ID              0x69

/*寄存器地址（手册第8章 Register mapping，Table 16）*/
#define LSM6DS3_REG_WHO_AM_I    0x0F	//器件ID寄存器
#define LSM6DS3_REG_CTRL1_XL    0x10	//加速度控制寄存器1
#define LSM6DS3_REG_CTRL2_G     0x11	//陀螺控制寄存器2
#define LSM6DS3_REG_CTRL3_C     0x12	//通用控制寄存器3
#define LSM6DS3_REG_OUT_TEMP_L  0x20	//温度输出低字节
#define LSM6DS3_REG_OUTX_L_G    0x22	//陀螺X轴输出低字节，连续6字节到0x27
#define LSM6DS3_REG_OUTX_L_XL   0x28	//加速度X轴输出低字节，连续6字节到0x2D

/*CTRL3_C位定义（手册9.14，Table 52）*/
#define LSM6DS3_CTRL3_BOOT      0x80	//重启内部存储器内容
#define LSM6DS3_CTRL3_BDU       0x40	//块数据更新：高低字节都读完才更新输出寄存器
#define LSM6DS3_CTRL3_H_LACTIVE 0x20	//中断输出电平，0为高有效
#define LSM6DS3_CTRL3_PP_OD     0x10	//中断引脚输出形式，0为推挽
#define LSM6DS3_CTRL3_SIM       0x08	//SPI接口模式，0为4线，1为3线
#define LSM6DS3_CTRL3_IF_INC    0x04	//多字节访问时地址自动递增
#define LSM6DS3_CTRL3_BLE       0x02	//大端/小端选择，0为低字节在低地址
#define LSM6DS3_CTRL3_SW_RESET  0x01	//软件复位，由硬件在下次启动完成后自动清零

/*加速度满量程FS_XL[1:0]（手册9.12）*/
#define LSM6DS3_XL_FS_2G        0x00
#define LSM6DS3_XL_FS_16G       0x04
#define LSM6DS3_XL_FS_4G        0x08
#define LSM6DS3_XL_FS_8G        0x0C

/*陀螺满量程FS_G[1:0]（手册9.13）*/
#define LSM6DS3_G_FS_245DPS     0x00
#define LSM6DS3_G_FS_500DPS     0x04
#define LSM6DS3_G_FS_1000DPS    0x08
#define LSM6DS3_G_FS_2000DPS    0x0C

/*输出数据率ODR[3:0]（手册Table 47、Table 51，加速度与陀螺编码相同）*/
#define LSM6DS3_ODR_POWER_DOWN  0x00
#define LSM6DS3_ODR_12_5HZ      0x10
#define LSM6DS3_ODR_26HZ        0x20
#define LSM6DS3_ODR_52HZ        0x30
#define LSM6DS3_ODR_104HZ       0x40
#define LSM6DS3_ODR_208HZ       0x50
#define LSM6DS3_ODR_416HZ       0x60
#define LSM6DS3_ODR_833HZ       0x70
#define LSM6DS3_ODR_1_66KHZ     0x80
#define LSM6DS3_ODR_3_33KHZ     0x90
#define LSM6DS3_ODR_6_66KHZ     0xA0

/*灵敏度（手册4.1 Table 3 Mechanical characteristics）*/
#define LSM6DS3_XL_SENS_MG_2G   0.061f	//mg/LSB
#define LSM6DS3_XL_SENS_MG_4G   0.122f
#define LSM6DS3_XL_SENS_MG_8G   0.244f
#define LSM6DS3_XL_SENS_MG_16G  0.488f
#define LSM6DS3_G_SENS_MDPS_245 8.75f	//mdps/LSB
#define LSM6DS3_G_SENS_MDPS_500 17.50f
#define LSM6DS3_G_SENS_MDPS_1K  35.0f
#define LSM6DS3_G_SENS_MDPS_2K  70.0f

/*当前配置对应的灵敏度，改量程时这两个宏要同步修改*/
#define LSM6DS3_XL_SENS_MG      LSM6DS3_XL_SENS_MG_2G
#define LSM6DS3_G_SENS_MDPS     LSM6DS3_G_SENS_MDPS_245

/*全局变量：存放初始化时读到的WHO_AM_I值，可用于OLED自检显示*/
extern uint8_t LSM6DS3_WhoAmI;

uint8_t LSM6DS3_Init(void);
uint8_t LSM6DS3_ReadReg(uint8_t RegAddress);
void LSM6DS3_WriteReg(uint8_t RegAddress, uint8_t Data);
void LSM6DS3_ReadRegs(uint8_t RegAddress, uint8_t *DataArray, uint8_t Count);
void LSM6DS3_GetAccRaw(int16_t *X, int16_t *Y, int16_t *Z);
void LSM6DS3_GetGyroRaw(int16_t *X, int16_t *Y, int16_t *Z);
void LSM6DS3_ReadAxes(volatile int16_t *Acc, volatile int16_t *Gyro);
float LSM6DS3_AccToG(int16_t Raw);
float LSM6DS3_GyroToDPS(int16_t Raw);

#endif
