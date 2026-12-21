#ifndef __RESISTANCEESTIMATOR_H
#define __RESISTANCEESTIMATOR_H

#include <stdint.h>

/*================== 高频注入法测电阻（500Hz，±360CCR） ==================
  从 CurrentLoop.c 拆出的无感测速/电阻估计模块。
  500Hz 方波本身由 MyHFI 模块产生并叠加到总 CCR；
  20kHz 中断只调用 ResistanceEstimator_Sample() 做 RC 逆滤波和填缓冲；
  40 点 RL 最小二乘在 TIM1 的 1ms 中断里由 ResistanceEstimator_BackgroundTask()
  处理。后台每处理完一个新的 2ms 窗口返回 1，并给出该窗口的平均 U/I 和
  在线 R，供 SpeedEstimator 更新 HF+EMF 低速测速和 PLL 粗估。
  ======================================================================*/
#define RID_WARM_SAMPLES	400				//进入后先等约20ms，避开瞬态

extern volatile int16_t RIdL_mOhm, RIdR_mOhm;		//估计电阻，mΩ，-1=未出结果
extern volatile int16_t RIdIppL, RIdIppR;			//2ms窗口内电流峰峰值，mA
extern volatile uint16_t RIdCount;					//已完成的2ms窗个数

/* 最近一个2ms窗口的同步平均端电压/电流，供 SpeedEstimator 使用 */
extern volatile int16_t RIdMeanUL_mV, RIdMeanUR_mV;
extern volatile int16_t RIdMeanIL_mA, RIdMeanIR_mA;

void ResistanceEstimator_Init(void);
void ResistanceEstimator_SetEnable(uint8_t En);

/* 每个20kHz采样调用一次：电流RC逆滤波 + 窗口填充（内部检查使能） */
void ResistanceEstimator_Sample(int16_t ActL, int16_t ActR,
                                int16_t PrevDutyL, int16_t PrevDutyR);

/* 每个1ms调用一次；处理完一个新2ms窗口返回1，否则返回0 */
uint8_t ResistanceEstimator_BackgroundTask(void);

#endif
