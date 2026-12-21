#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*================== 7E 无感测速：速度环只吃反电动势 ==================
  不接编码器，速度反馈完全来自 Motor.c 的 GetSpeed_FromEMF()：
      1ms 估算 EmfSpdL/R -> 8ms 一阶低通 SpdFiltL/R（Q4）
      50ms 速度环节拍把 SpdFilt 四舍五入成 SpdActL/R（rpm）
  反电动势的固有特点：
      · 零速时反电动势为 0，低速段估算噪声大、有死区；
      · Ra/Ce 标定误差、MOS 压降、温漂会变成转速的慢偏置；
      · 没有编码器的绝对基准，长时间位置环会随偏置漂移。
  这正是"采购不到编码电机"时要接受的代价。
======================================================================*/
#define SL_TS_MS			50
#define MAX_SPEED_RPM   450

/*实测转速，输出轴rpm，50ms刷新（来自反电动势）*/
extern volatile int16_t SpdActL, SpdActR;
/*速度给定，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*反电动势估算的 8ms 低通值，Q4（1/16 rpm）*/
extern volatile int32_t SpdFiltL, SpdFiltR;
/*1=速度环运行（输出写CurRefL/R），0=不干预*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
void SpeedLoop_SetEnable(uint8_t En);
/*每50ms调用一次：由 SpdFilt 得到 SpdAct，并按速度误差做PI*/
void SpeedLoop_Update(void);
/*每1ms调用一次：EmfSpd -> SpdFilt，8ms 一阶低通*/
void SpeedLoop_FilterTick(void);

#endif
