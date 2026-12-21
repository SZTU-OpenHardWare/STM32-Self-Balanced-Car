#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*================== 速度环：只保留PID参数和更新接口 ==================
   测速逻辑（EMF、在线R、8ms低通、SpdAct）全部在 SpeedObserver.c/.h。
   速度和反馈由 SpeedObserver 提供；本模块只做速度PI。
   ====================================================================*/
#define SL_TS_MS			50
#define MAX_SPEED_RPM   450

/*速度给定，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*1=速度环运行（输出写CurRefL/R），0=不干预*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
void SpeedLoop_SetEnable(uint8_t En);
/*每50ms调用一次：按 SpdAct 与 SpdRef 的误差做PI*/
void SpeedLoop_Update(void);

#endif
