#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*================== 测速（速度环 PI 已回退，本模块只提供转速） ==================*/
/*采样周期与编码器读取同步：50ms，即20Hz。由 Encoder_Get 的增量决定*/
#define SL_TS_MS			50
/*编码器增量换算输出轴rpm，Q12：60/(44×0.05×9.27666)×4096 = 2.93994×4096 = 12042*/
#define SL_ENC_TO_RPM_Q12	12042

/*实测转速，输出轴rpm，50ms刷新一次*/
extern volatile int16_t SpdActL, SpdActR;
/*平滑后的转速，Q4（1/16 rpm），供20kHz电流环算反电动势前馈*/
extern volatile int32_t SpdFiltL, SpdFiltR;

void SpeedLoop_Init(void);
/*每50ms调用一次，传入编码器增量，只换算转速，不干预电流指令*/
void SpeedLoop_Update(int16_t EncL, int16_t EncR);
/*每1ms调用一次，把50ms阶梯状的转速平滑成连续量，供反电动势前馈使用*/
void SpeedLoop_FilterTick(void);

#endif
