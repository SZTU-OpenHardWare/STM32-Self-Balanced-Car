#ifndef __ADC_H
#define __ADC_H

#include <stdint.h>

/*电流标定参数（改接线或换运放时只需改这两个宏）*/
/*零点：1.65V对应0A，即12位ADC的中点2048LSB*/
#define ADC_CURRENT_ZERO_LSB_L				2048
#define ADC_CURRENT_ZERO_LSB_R				2048
/*灵敏度：2A电枢电流对应1V输出偏移，即2A/V
  1LSB = 3300mV / 4096 = 0.80566mV
  1LSB对应的电流 = 0.80566mV × 2A/V = 1.6113mA
  以1/10000mA为单位存灵敏度，避免整数运算丢精度
  量程 = ±2048LSB × 1.6113mA = ±3.3A*/
#define ADC_CURRENT_MA_PER_LSB_X10000		16113

/*电流通道编号：0=左电机(PA2/ADC1_IN2)，1=右电机(PA3/ADC1_IN3)
  右轮采样电阻的接法与左轮相反，故右轮一律“先减零点再取相反数”，
  这样两轮的正电流都代表同一转动方向，电流环与显示共用同一套符号*/
#define ADC_CURRENT_LEFT				0
#define ADC_CURRENT_RIGHT				1

/*运行时零点：上电默认取ADC_CURRENT_ZERO_LSB，可由ADC_SetZero在零电流时重新校准*/
extern volatile uint16_t ADC_CurrentZero[2];

/*注意：函数名ADC_Init已被标准外设库占用，故这里用ADC_CurrentInit*/
void ADC_CurrentInit(void);
void ADC_SetZero(uint8_t Channel, uint16_t RawZero);

uint16_t ADC_GetRaw(uint8_t Channel);
int16_t ADC_RawToDeltaLSB(uint8_t Channel, uint16_t Raw);
int16_t ADC_RawToCurrentmA(uint8_t Channel, uint16_t Raw);
float ADC_RawToCurrentA(uint8_t Channel, uint16_t Raw);
int16_t ADC_GetCurrentmA(uint8_t Channel);
float ADC_GetCurrentA(uint8_t Channel);

#endif
