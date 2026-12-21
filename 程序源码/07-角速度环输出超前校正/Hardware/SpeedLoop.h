#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*================== 速度环：测速 + PI，输出即电流环目标 ==================*/
/*采样周期与编码器读取同步：50ms，即20Hz。由 Encoder_Get 的增量决定*/
#define SL_TS_MS			50
/*编码器增量换算输出轴rpm，Q12：60/(44×0.05×9.27666)×4096 = 2.93994×4096 = 12042*/
#define SL_ENC_TO_RPM_Q12	12042
#define MAX_SPEED_RPM   1000		/* 目标转速上限，直立页与速度页共用，摇杆满杆即此值 */
/*实测转速，输出轴rpm，50ms刷新一次*/
extern volatile int16_t SpdActL, SpdActR;
/*速度给定，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*平滑后的转速，Q4（1/16 rpm），供20kHz电流环算反电动势前馈*/
extern volatile int32_t SpdFiltL, SpdFiltR;
/*1=速度环运行（输出写CurRefL/R），0=不干预（电流指令由主循环按键给出）*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
/*速度环使能/关闭，0->1时清积分并把平滑转速锚到实测值*/
void SpeedLoop_SetEnable(uint8_t En);
/*每50ms调用一次，只换算转速，不干预电流指令*/
void SpeedRPM_Update(int16_t EncL, int16_t EncR);
/*每50ms调用一次，换算转速并按转速误差做PI；使能时输出写CurRefL/CurRefR（mA）*/
void SpeedLoop_Update(int16_t EncL, int16_t EncR);
/*每1ms调用一次，把50ms阶梯状的转速平滑成连续量，供反电动势前馈使用*/
void SpeedLoop_FilterTick(void);

#endif
