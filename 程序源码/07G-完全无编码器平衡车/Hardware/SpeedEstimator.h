#ifndef __SPEEDESTIMATOR_H
#define __SPEEDESTIMATOR_H

#include <stdint.h>
#include "MyEMFCalculator.h"
#include "MyPLL.h"

/*================== 无感测速模块（02F） ==================
  本模块集中放 02F 的所有无感测速算法：
    1) 低速段 HF+EMF：2ms 平均 U/I + HFI 在线 R（PLL 段 <200rpm 回低速段）；
    2) 高速段 EMF+PLL：20kHz 瞬时 EMF -> 5kHz 正交 PLL（HF+EMF 段 >220rpm 进高速段）；
       反电动势估算在 MyEMFCalculator.c/.h，锁相环内核在 MyPLL.c/.h，
       每轮分别持有一个 MyEMFCalculator_t 和一个 MyPLL_t 实例；
    3) 用 2ms 平均 EMF + 宏定义 R 粗估 6 次谐波频率，设置 EMF 高通/低通；
    4) 两段式模式切换和各轮 HFI 使能。

  数据入口：
    SpeedEstimator_SampleEmf()       每 20kHz：MyEMFCalculator_Sample()
                                     做电流逆滤波、算瞬时 EMF、4 点平均，
                                     再送 PLL 的 5kHz 采样。
    SpeedEstimator_UpdateOneWheel()  每 1ms 调用一次，左右轮交替：每拍只更新
                                      一轮的 EmfSpd、PLL 粗估和 PLL 环，
                                      单轮仍保持 2ms 更新周期；该轮 PllRun
                                      时最多 2 次 CalcRpm。
    SpeedEstimator_Tick1ms()         每 1ms：HF+EMF 平滑。
    SpeedEstimator_Update10ms()      每 10ms：HfEmfSpd 更新、两段式切换。

  速度环反馈使用两段式 SenSpd；本模块同时给出 HfEmfSpd/PllSpd/SenSpd
  供速度环、OLED 和串口使用。电阻在线估计由 ResistanceEstimator 完成。 */

/* 两段式无感测速切换：
   HF+EMF >220rpm 且 PLL 已有效锁定、PllSpd>=200rpm 才进 PLL；
   PLL 段 PllSpd<200rpm 或 PLL 失锁（无效）时回 HF+EMF，连续 5 拍确认。 */
#define SEN_SWITCH_RPM			220
#define SEN_SWITCH_HYST_RPM		20		//切换迟滞：HF+EMF >220rpm 进 PLL，PLL <200rpm 回 HF+EMF
#define SEN_SWITCH_CONFIRM_TICKS	5

/* PLL 预启动转速：低速 HF+EMF 模式下，|HfEmfSpd| 达到此值时重新给 PLL 送
   20kHz 瞬时 EMF，提前锁定；低于此值且还没进 PLL 段时停掉该轮瞬时 EMF 计算，
   避免低速/静止时白跑 20kHz 软浮点链路把主循环挤卡。 */
#define PLL_RUN_RPM				120
#define PLL_RUN_HYST_RPM		20			//门控迟滞：启动 120rpm，降到 100rpm 才停

typedef struct
{
	/* ---- EMF+PLL 高速测速 ---- */
	MyEMFCalculator_t emf;	//该轮反电动势估算实例
	MyPLL_t pll;			//该轮锁相环实例
} SpeedEstimator_t;

/* HF+EMF 低速段内部量/输出，供显示、串口和电流环前馈使用 */
extern volatile int16_t EmfSpdL, EmfSpdR;		//2ms 平均 EMF 原始转速，输出轴 rpm
extern volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的 EMF 转速，Q4
extern volatile int16_t HfEmfSpdL, HfEmfSpdR;	//HF+EMF 低速测速，输出轴 rpm
extern volatile int16_t PllSpdL, PllSpdR;		//EMF+PLL 高速测速，输出轴 rpm
extern volatile int16_t SenSpdL, SenSpdR;		//两段式选中的无感转速
extern volatile uint8_t SenModeL, SenModeR;		//0=HF+EMF，1=EMF+PLL
extern volatile uint8_t HfiEnL, HfiEnR;			//1=该轮允许 500Hz HFI

void SpeedEstimator_Init(void);
void SpeedEstimator_Reset(void);
void SpeedEstimator_ResetSample(void);

/* 每 20kHz 调用：两轮通过 MyEMFCalculator 做瞬时 EMF，4 点平均后送 PLL */
void SpeedEstimator_SampleEmf(int16_t ActL, int16_t ActR,
                              int16_t PrevDutyL, int16_t PrevDutyR);

/* 每 1ms 调用一次（仅速度页/直立页）：内部左右轮交替，每拍只更新一轮。
   该轮用在线 R 更新 EmfSpd，PllRun 时再用宏 R 更新 PLL 粗估并跑 PLL 环；
   单轮更新周期仍为 2ms。RmL/RmR 为在线 R，mΩ，<=0 时回退宏。 */
void SpeedEstimator_UpdateOneWheel(int16_t UmVL, int16_t ImAL, int16_t RmL,
                                   int16_t UmVR, int16_t ImAR, int16_t RmR);

/* 每 1ms 调用：HF+EMF 一阶平滑 */
void SpeedEstimator_Tick1ms(void);

/* 每 10ms 调用：HfEmfSpd 更新和两段式切换（HF 段比 HF、PLL 段比 PLL） */
void SpeedEstimator_Update10ms(void);

#endif
