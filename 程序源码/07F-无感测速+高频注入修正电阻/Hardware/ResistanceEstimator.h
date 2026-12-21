#ifndef __RESISTANCEESTIMATOR_H
#define __RESISTANCEESTIMATOR_H

#include <stdint.h>

/*================== 高频注入法测电阻（500Hz，±360CCR） ==================*/
/*注入方波幅度与周期；RIdL/RIdR 单位 mΩ，-1 表示尚未得到有效结果*/
#define RID_INJ_CCR			360				//±360CCR = ±1.26V，PWM_ARR=3600
#define RID_PERIOD_N		40				//20kHz / 500Hz = 2ms
#define RID_WARM_SAMPLES	400				//进入后先等约20ms，避开瞬态

extern volatile int16_t RIdL_mOhm, RIdR_mOhm;
extern volatile int16_t RIdIppL, RIdIppR;
extern volatile uint16_t RIdCount;
extern volatile uint8_t RIdEn;				//1=注入和估计都打开
extern volatile uint8_t RIdPhase;			//0~39，500Hz方波相位
/*最近一个2ms窗的平均端电压/电流，供主循环用在线R更新EMF转速*/
extern volatile int16_t RIdMeanUL_mV, RIdMeanUR_mV;
extern volatile int16_t RIdMeanIL_mA, RIdMeanIR_mA;

/*电阻估计控制/后台/采样接口*/
void RId_SetEnable(uint8_t En);
void RId_BackgroundTask(int *Ra_mOhm_L, int *Ra_mOhm_R);
void InvFilter_CurrentSample(int16_t ActL, int16_t ActR,
                             int16_t PrevDutyL, int16_t PrevDutyR);

/*把高频方波叠加到两路原始CCR上；HFIPhase<20为正，否则为负；超出±PWM_ARR会限幅*/
void Add_HFItoCCR(int16_t HFI_amp, uint8_t HFIPhase,
                  volatile int16_t *CCR_OriginalL, volatile int16_t *CCR_OriginalR);

#endif
