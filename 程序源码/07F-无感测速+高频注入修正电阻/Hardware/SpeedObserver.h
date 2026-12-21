#ifndef __SPEEDOBSERVER_H
#define __SPEEDOBSERVER_H

#include <stdint.h>

/*测速观测器：在线R + 2ms平均U/I → EMF → 8ms低通 → SpdAct*/
extern volatile int16_t SpdActL, SpdActR;		//输出轴rpm，速度环/Balance/显示使用

void SpeedObserver_Init(void);
void SpeedObserver_Anchor(void);				//把平滑器锚到当前EmfSpd
void SpeedObserver_UpdateEMF(int16_t UmVL, int16_t ImAL, int RaL_mOhm,
                             int16_t UmVR, int16_t ImAR, int RaR_mOhm);
void SpeedObserver_FilterTick(void);			//1ms，8ms一阶低通
void SpeedObserver_Update(void);				//50ms，SpdFilt Q4 -> SpdAct rpm

#endif
