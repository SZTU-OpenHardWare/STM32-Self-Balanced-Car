#ifndef __SPEEDESTIMATOR_H
#define __SPEEDESTIMATOR_H

#include <stdint.h>

/*================== 无感测速模块（02F） ==================
  本模块集中放 02F 的所有无感测速算法：
    1) <200rpm 的 HF+EMF 低速测速：2ms 平均 U/I + HFI 在线 R；
    2) >200rpm 的 EMF+PLL 高速测速：20kHz 瞬时 EMF -> 5kHz 正交 PLL；
    3) 用 2ms 平均 EMF + 宏定义 R 粗估 6 次谐波频率，设置 EMF 高通/低通；
    4) 两段式模式切换和各轮 HFI 使能。

  数据入口：
    SpeedEstimator_SampleEmf()       每 20kHz：电流逆滤波、算瞬时 EMF、
                                     4 点平均后送 PLL 的 5kHz 采样。
    SpeedEstimator_UpdateEmfWindow() 每 2ms：用平均 U/I 和在线 R 更新
                                     HF+EMF 低速转速；同时用宏定义 R 粗估
                                     6 次谐波频率并更新 HPF/LPF。
    SpeedEstimator_PllUpdate()       每 2ms：播种、PLL 环路更新、输出 PllSpd。
    SpeedEstimator_Tick1ms()         每 1ms：HF+EMF 平滑。
    SpeedEstimator_Update10ms()      每 10ms：HfEmfSpd 更新、两段式切换。

  速度环仍用编码器 SpdAct；本模块输出只用于无感测速、OLED 和串口。
  电阻在线估计由 ResistanceEstimator 模块完成。 */
#define EP_SAMPLE_HZ		5000.0f		//PLL 混频/滤波采样率
#define EP_LOOP_TS_S		0.002f		//环路更新周期（500Hz）

/* EMF 高通：动态取粗估 6 次换向谐波频率的 0.8 倍；未播种/失锁时退回固定值 */
#define EP_EMF_HPF_HZ		150.0f
#define EP_EMF_HPF_RATIO	0.8f
/* EMF 低通：截止 = 1.5 × 粗估 6 次换向谐波频率 */
#define EP_EMF_LPF_RATIO	1.5f
#define EP_PD_LP_HZ			150.0f		//I/Q 两级低通截止
#define EP_LOOP_FN_HZ		25.0f		//PLL 自然频率（提高带宽以跟踪快速加减速）
#define EP_LOOP_ZETA		0.8f		//阻尼比

/* 粗估频率一致性保护：PLL 频率偏离宏 R 粗估超过窗口并连续确认后，
   用粗估转速重新播种，防止锁到 3 次/12 次等非目标谐波。 */
#define EP_COARSE_GUARD_LO		0.75f
#define EP_COARSE_GUARD_HI		1.35f
#define EP_COARSE_GUARD_TICKS	5

/* 频率/转速范围与换向事件换算 */
#define EP_FREQ_MIN_HZ		10.0f
#define EP_FREQ_MAX_HZ		1400.0f
#define EP_EVENTS_PER_REV	6.0f		//2 电刷、3 换向片：每转子转换向事件数
#define EP_GEAR_RATIO		9.27666f
#define EP_SEED_MIN_RPM		60.0f		//只允许在这个输出轴转速以上由宏定义 R 粗估播种

/* 有效幅值：I/Q 复包络幅值，单位 mV；低于门限持续 500ms 清状态 */
#define EP_LOCK_AMP_MV		10.0f
#define EP_LOST_TIMEOUT_TICKS	250

/* 1Hz 对应的 NCO 相位增量：2^32 / 5000 */
#define EP_PHASE_PER_HZ		858993.4592f

/* 20kHz 瞬时 EMF：输出电流 100µs RC 逆滤波 + 可选 L·di/dt 补偿 */
#define EMF_RC_A_Q8			155
#define EMF_RC_INV_Q8		651
#define EMF_PLL_L_COMP		1		//1=减 L·di/dt；0=严格只用 U-I·R

/* 两段式无感测速切换 */
#define SEN_SWITCH_RPM			150
#define SEN_SWITCH_CONFIRM_TICKS	5
#define SEN_SWITCH_USE_ENCODER	1

typedef struct
{
	/* ---- EMF+PLL 高速测速 ---- */
	uint32_t phase;			//NCO 相位累加器
	uint32_t f_word;		//每个 5kHz 采样的相位增量
	float f_int;			//频率积分器，Hz
	float f_est;			//最近一次 PLL 频率，Hz
	float f_out;			//最近一次有效时的频率，Hz，用于短时保持
	float kp;				//比例，Hz/rad
	float ki;				//积分，Hz/(rad·s)
	float phase_error;		//鉴相器输出，rad

	int32_t hp_alpha;		//EMF 高通系数，Q15；随粗估 6 次谐波频率更新
	int32_t lp_alpha;		//EMF 低通系数，Q15；1.5 × 粗估 6 次谐波频率
	int32_t pd_alpha;		//I/Q 低通系数，Q12
	int32_t dc;				//反电动势直流估计，mV
	int32_t lp;				//EMF 低通状态，mV
	int32_t i1, i2;			//同相支路两级低通，mV
	int32_t q1, q2;			//正交支路两级低通，mV
	float f_coarse;			//宏定义 R 粗估的 6 次谐波频率，Hz
	float coarse_rpm;		//宏定义 R 粗估的输出轴转速，rpm，带方向

	uint16_t low_amp_count;	//低幅值连续计数
	uint8_t bad_freq_count;	//PLL 频率偏离粗估的连续确认计数
	uint8_t seeded;			//1=PLL 已播种/正在跟踪
	uint8_t valid;			//1=当前复包络幅值足够

	/* ---- 20kHz 瞬时 EMF 采样 ---- */
	int32_t emf_prev_act;	//上一拍 ADC 电流，mA
	int32_t emf_prev_inv;	//上一拍逆滤波电流，Q8 mA
	int32_t emf_sum;		//4点平均累加，mV
	uint8_t emf_div;		//4点平均计数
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

/* 每 20kHz 调用：两轮瞬时 EMF 采样，4 点平均后送 PLL */
void SpeedEstimator_SampleEmf(int16_t ActL, int16_t ActR,
                              int16_t PrevDutyL, int16_t PrevDutyR);

/* 每 2ms（ResistanceEstimator 处理完新窗口后）调用：更新两轮 HF+EMF 原始
   转速和 PLL 粗估/滤波器截止。RmL/RmR 为在线 R，mΩ，<=0 时回退宏。 */
void SpeedEstimator_UpdateEmfWindow(int16_t UmVL, int16_t ImAL, int16_t RmL,
                                    int16_t UmVR, int16_t ImAR, int16_t RmR);

/* 每 2ms 调用（仅速度界面）：PLL 播种、环路更新、PllSpd 输出 */
void SpeedEstimator_PllUpdate(void);

/* 每 1ms 调用：HF+EMF 一阶平滑 */
void SpeedEstimator_Tick1ms(void);

/* 每 10ms 调用：HfEmfSpd 更新和两段式切换（EncL/EncR 为编码器 rpm） */
void SpeedEstimator_Update10ms(int16_t EncL, int16_t EncR);

#endif
