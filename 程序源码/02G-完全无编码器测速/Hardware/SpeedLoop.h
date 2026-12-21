#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*============ 02G 速度环：两段式无感反馈 + 给定平滑 + PI ============*/
/*速度环节拍：10ms，即100Hz；反馈取 SpeedEstimator 的 SenSpd*/
#define SL_TS_MS			10
#define MAX_SPEED_RPM   900
/*速度指令最大变化率，输出轴 rpm/s；10ms 节拍下每拍最多 1rpm*/
#define SL_REF_RATE_RPM_S	100
#define SL_REF_STEP_RPM		((SL_REF_RATE_RPM_S * SL_TS_MS) / 1000)
/*速度环实际转速（两段式无感 SenSpd），输出轴rpm，10ms刷新*/
extern volatile int16_t SpdActL, SpdActR;
/*速度指令目标：遥控器和按键直接写这里，由 SpeedLoop 每 10ms 平滑到 SpdRef*/
extern volatile int16_t SpdCmdL, SpdCmdR;
/*平滑后的速度给定，速度 PI 实际使用，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*1=速度环运行（输出写CurRefL/R），0=不干预（电流指令由主循环按键给出）*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
/*速度环使能/关闭，0->1时清积分*/
void SpeedLoop_SetEnable(uint8_t En);
/*每10ms调用一次：SpdAct取 SenSpd，SpdRef向SpdCmd平滑，使能时输出写CurRefL/R*/
void SpeedLoop_Update(void);

#endif
