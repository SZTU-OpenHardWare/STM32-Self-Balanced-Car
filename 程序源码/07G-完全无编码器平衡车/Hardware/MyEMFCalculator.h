#ifndef __MYEMFCALCULATOR_H
#define __MYEMFCALCULATOR_H

#include <stdint.h>

/*================== 反电动势估算 ==================
  本模块负责两类反电动势相关计算：
    1) 20kHz 瞬时 EMF：
       输出电流 100µs RC 逆滤波 -> E = U - I·R_macro - L·di/dt
       -> 每 4 点取平均，得到 5kHz 的 EMF 采样，供 MyPLL 使用；
    2) 2ms 平均 EMF 转速：
       用平均端电压、平均电流和指定电阻算 EMF，再按 Ce 换算输出轴 rpm，
       同时供 HF+EMF 低速段（在线 R）和 PLL 粗估（宏 R）使用。

  每个轮子持有一个 MyEMFCalculator_t 实例；wheel 在初始化时固定。
  电机 R/L/Ce 参数仍在 Motor.h，PLL 内核在 MyPLL.c/.h。
  ==================================================*/

/* 20kHz 瞬时 EMF：输出电流 100µs RC 逆滤波 + 可选 L·di/dt 补偿 */
#define EMF_RC_A_Q8			155
#define EMF_RC_INV_Q8		651
#define EMF_PLL_L_COMP		1		//1=减 L·di/dt；0=严格只用 U-I·R

typedef struct
{
	/* ---- 20kHz 瞬时 EMF 采样 ---- */
	int32_t emf_prev_act;	//上一拍 ADC 电流，mA
	int32_t emf_prev_inv;	//上一拍逆滤波电流，Q8 mA
	int32_t emf_sum;		//4点平均累加，mV
	uint8_t emf_div;		//4点平均计数
	uint8_t wheel;			//1=左轮，2=右轮；决定使用哪组 R/L/Ce 宏
} MyEMFCalculator_t;

/* 初始化实例并绑定轮号；同时清 20kHz 采样历史 */
void MyEMFCalculator_Init(MyEMFCalculator_t *calc, uint8_t wheel);

/* 只清 20kHz 瞬时 EMF 的 RC 滤波/4点平均历史，不改轮号 */
void MyEMFCalculator_ResetSample(MyEMFCalculator_t *calc);

/* 每 20kHz 调用一次，算一拍瞬时 EMF 并累加到 4 点平均。
   返回 1=本拍凑满 4 点，*EmfMv 为新的 5kHz 平均 EMF（mV）；
   返回 0=尚未凑满，*EmfMv 不变。 */
uint8_t MyEMFCalculator_Sample(MyEMFCalculator_t *calc,
                               int16_t Act, int16_t PrevDuty,
                               int16_t *EmfMv);

/* 用 2ms 平均 U/I 和指定 R 算输出轴转速，rpm。
   RaMohm<=0 时回退该轮的 EMF_RA_MOHM_L/R 宏；返回值为带方向的 rpm。 */
int16_t MyEMFCalculator_CalcRpm(const MyEMFCalculator_t *calc,
                                int16_t UmV, int16_t ImA, int16_t RaMohm);

#endif
