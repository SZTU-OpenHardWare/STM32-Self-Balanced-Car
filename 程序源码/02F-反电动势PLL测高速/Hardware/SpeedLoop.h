#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*============ 02F 速度环：编码器反馈 + PI ============*/
/*速度环节拍：10ms，即100Hz；编码器按50ms窗口采样，作为速度环反馈*/
#define SL_TS_MS			10
#define SL_ENC_TS_MS		50
/*编码器增量换算输出轴rpm，Q12：60/(44×0.05×9.27666)×4096 = 2.93994×4096 = 12042*/
#define SL_ENC_TO_RPM_Q12	12042
#define MAX_SPEED_RPM   900
/*速度环实际转速（编码器测速），输出轴rpm，50ms刷新；10ms速度环PI使用该反馈*/
extern volatile int16_t SpdActL, SpdActR;
/*编码器测速，输出轴rpm，50ms刷新；既做速度环反馈，也供无感模式切换/显示*/
extern volatile int16_t EncSpdL, EncSpdR;
/*速度给定，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*1=速度环运行（输出写CurRefL/R），0=不干预（电流指令由主循环按键给出）*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
/*速度环使能/关闭，0->1时清积分*/
void SpeedLoop_SetEnable(uint8_t En);
/*每10ms调用一次：SpdAct取编码器 EncSpd，使能时输出写 CurRefL/CurRefR（mA）*/
void SpeedLoop_Update(void);
/*每50ms调用一次：更新编码器测速，供速度环反馈/无感切换/显示*/
void SpeedLoop_EncoderUpdate(int16_t EncL, int16_t EncR);

#endif
