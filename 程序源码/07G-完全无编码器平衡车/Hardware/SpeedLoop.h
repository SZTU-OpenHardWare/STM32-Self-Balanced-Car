#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

#include <stdint.h>

/*================== 速度环：PID参数和更新接口 ==================
   测速逻辑（20kHz EMF、HF+EMF、EMF+PLL、两段式）全部在
   SpeedEstimator.c/.h/MyPLL.c/.h/MyEMFCalculator.c/.h 中。
   SpdAct 是测量链 SenSpd 的反馈量，本模块仍保留 07F 的 50ms 速度 PI。
   ====================================================================*/
#define SL_TS_MS			50
#define MAX_SPEED_RPM   450
/* 非对称速度指令限速：加速（速度幅值增大）限制 100rpm/s，
   减速（速度幅值减小/回零）不限制。50ms 一拍对应 5rpm。 */
#define SL_ACCEL_RPM_S		100
#define SL_ACCEL_STEP_RPM	((SL_ACCEL_RPM_S * SL_TS_MS) / 1000)

/*速度环实际转速（两段式无感 SenSpd），输出轴rpm，由 SpeedLoop_Update 更新*/
extern volatile int16_t SpdActL, SpdActR;
/*速度给定，输出轴rpm，两轮各自独立*/
extern volatile int16_t SpdRefL, SpdRefR;
/*经过加速限速后的实际速度指令，速度环/直立环都用它*/
extern volatile int16_t SpdRefCmdL, SpdRefCmdR;
/*1=速度环运行（输出写CurRefL/R），0=不干预*/
extern volatile uint8_t SpdLoopEn;

void SpeedLoop_Init(void);
void SpeedLoop_SetEnable(uint8_t En);
/*把实际速度指令清零；进入/退出/启停时调用，避免沿用上一轮残余指令*/
void SpeedLoop_ResetRamp(void);
/*每50ms且在速度环或直立环运行时调用：按非对称限速更新 SpdRefCmdL/R*/
void SpeedLoop_UpdateRamp(void);
/*每50ms调用一次：SpdAct=SenSpd，使能时按 SpdAct 与限速后 SpdRefCmd 的误差做PI*/
void SpeedLoop_Update(void);

#endif
