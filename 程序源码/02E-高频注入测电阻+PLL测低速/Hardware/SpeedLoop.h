#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*============ 02E 速度环：沿用 02D 的高频注入修正后反电动势测速 + PI ============*/
/*02E 的 SpeedEstimator PLL 只做低速观测，输出不进入本速度环。*/
/*速度环节拍：10ms，即100Hz；编码器仍按50ms窗口采样，只做显示对比，不进入速度反馈*/
#define SL_TS_MS			10
#define SL_ENC_TS_MS		50
/*编码器增量换算输出轴rpm，Q12：60/(44×0.05×9.27666)×4096 = 2.93994×4096 = 12042*/
#define SL_ENC_TO_RPM_Q12	12042
#define MAX_SPEED_RPM   900
/*速度环实际转速（EMF+高频注入修正R），输出轴rpm，10ms刷新；只来自8ms平滑后的EMF*/
extern volatile int16_t SpdActL, SpdActR;
/*编码器测速，输出轴rpm，50ms刷新，仅显示/相对误差对比*/
extern volatile int16_t EncSpdL, EncSpdR;
/*速度给定，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*平滑后的反电动势转速，Q4（1/16 rpm），速度反馈来源*/
extern volatile int32_t SpdFiltL, SpdFiltR;
/*1=速度环运行（输出写CurRefL/R），0=不干预（电流指令由主循环按键给出）*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
/*速度环使能/关闭，0->1时清积分并把平滑转速锚到当前SpdAct*/
void SpeedLoop_SetEnable(uint8_t En);
/*每10ms调用一次：SpdAct取8ms平滑后的EMF，再做PI；
  使能时输出写CurRefL/CurRefR（mA）*/
void SpeedLoop_Update(void);
/*每50ms调用一次：只更新编码器显示测速，不参与SpdAct和PI*/
void SpeedLoop_EncoderUpdate(int16_t EncL, int16_t EncR);
/*每1ms调用一次，对反电动势估算值做8ms低通*/
void SpeedLoop_FilterTick(void);

#endif
