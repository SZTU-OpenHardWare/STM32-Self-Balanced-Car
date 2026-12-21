#ifndef __MYPLL_H
#define __MYPLL_H

#include <stdint.h>

/*================== 反电动势锁相环（EMF+PLL，定点版） ==================
  本模块只封装 5kHz 正交锁相环内核：
    - 输入：4 点平均后的瞬时反电动势，mV，5kHz；
    - 内部：EMF 高通/低通、NCO 正交混频、I/Q 两级低通、PI 环路；
    - 输出：f_out 换算出的输出轴转速（rpm，只取幅值）。

  运行期全部为定点：
    频率 Q4 Hz（1 LSB=0.0625Hz），鉴相误差 Q12 rad，
    输出轴转速为 int16 rpm（1 LSB=1rpm）。
  设计参数仍为 5kHz 采样、25Hz 自然频率、ζ=0.8；
  kp=40Hz/rad、ki*Ts=7.85398Hz/(rad·s)，已折成整数乘移常数。

  20kHz 瞬时 EMF 采样、4 点平均、HF+EMF 低速测速和两段式切换仍在
  SpeedEstimator 中；每轮 SpeedEstimator 持有一个 MyPLL_t 实例。
  2ms 更新流程：
    MyPLL_SetCoarseRpm()  每 2ms 用宏 R 粗估更新截止频率和播种值；
    MyPLL_Update()        未播种时自动播种，再跑一次 PLL 环路；
    MyPLL_GetOutputRpm()  读出 PLL 有效频率对应的 rpm。
  20kHz 链路：
    MyPLL_Sample()        每个 5kHz 点做滤波、混频和 I/Q 解调。
  ==============================================================*/
#define EP_FREQ_Q4_MIN		160		//10Hz
#define EP_FREQ_Q4_MAX		22400	//1400Hz

/* EMF 高通：动态取粗估 6 次换向谐波频率的 0.8 倍；未播种/失锁时退回固定值 */
#define EP_EMF_HPF_Q4		2400	//150Hz，MyPLL_Clear 的固定粗估频率
#define EP_EMF_HPF_NUM		4		//0.8
#define EP_EMF_HPF_DEN		5
/* EMF 低通：截止 = 1.5 × 粗估 6 次换向谐波频率 */
#define EP_EMF_LPF_NUM		3		//1.5
#define EP_EMF_LPF_DEN		2

/* I/Q 两级低通截止 150Hz，5kHz 采样下的 Q12 系数 */
#define EP_PLL_PD_ALPHA_Q12	704

/* 环路增益：由 25Hz、ζ=0.8、Ts=2ms 折算成整数乘移 */
#define EP_PLL_KP_MUL		5		//kp*e：Q4 Hz / Q12 rad
#define EP_PLL_KP_SHIFT		5
#define EP_PLL_KI_MUL		1005	//ki*Ts*e：Q4 Hz / Q12 rad
#define EP_PLL_KI_SHIFT		15

/* 粗估频率一致性保护：PLL 频率偏离粗估超过窗口并连续确认后，
   用粗估转速重新播种，防止锁到 3 次/12 次等非目标谐波。 */
#define EP_COARSE_GUARD_LO_PCT	75		//0.75
#define EP_COARSE_GUARD_HI_PCT	135		//1.35
#define EP_COARSE_GUARD_TICKS	5

/* 转速/频率换算：rpm -> f_q4、f_q4 -> rpm 的 Q8/Q16 系数 */
#define EP_FREQ_Q4_PER_RPM_Q8	3800
#define EP_RPM_Q16_PER_FREQ_Q4	4415
#define EP_PHASE_WORD_PER_Q4	53687	//1 Q4 Hz 对应的 NCO 相位增量

#define EP_SEED_MIN_RPM		60		//只允许在这个输出轴转速以上由粗估播种

/* 有效幅值：I/Q 复包络幅值，单位 mV；低于门限持续 500ms 清状态 */
#define EP_LOCK_AMP2		100		//(10mV)^2
#define EP_LOST_TIMEOUT_TICKS	250

typedef struct
{
	uint32_t phase;			//NCO 相位累加器
	uint32_t f_word;		//每个 5kHz 采样的相位增量
	int32_t f_int_q4;		//频率积分器，Q4 Hz
	int32_t f_est_q4;		//最近一次 PLL 频率，Q4 Hz
	int32_t f_out_q4;		//最近一次有效时的频率，Q4 Hz，用于短时保持
	int32_t phase_error_q12;	//鉴相器输出，Q12 rad

	int32_t hp_alpha;		//EMF 高通系数，Q15；随粗估 6 次谐波频率更新
	int32_t lp_alpha;		//EMF 低通系数，Q15；1.5 × 粗估 6 次谐波频率
	int32_t pd_alpha;		//I/Q 低通系数，Q12
	int32_t dc;				//反电动势直流估计，mV
	int32_t lp;				//EMF 低通状态，mV
	int32_t i1, i2;			//同相支路两级低通，mV
	int32_t q1, q2;			//正交支路两级低通，mV
	int32_t f_coarse_q4;	//粗估的 6 次谐波频率，Q4 Hz
	int32_t f_cutoff_q4;	//上次计算 HPF/LPF 系数时的粗估频率，Q4 Hz
	int16_t coarse_rpm;		//粗估的输出轴转速，rpm，带方向

	uint16_t low_amp_count;	//低幅值连续计数
	uint8_t bad_freq_count;	//PLL 频率偏离粗估的连续确认计数
	uint8_t seeded;			//1=PLL 已播种/正在跟踪
	uint8_t valid;			//1=当前复包络幅值足够
} MyPLL_t;

/* 初始化系数并清状态；每个轮子上电初始化一次 */
void MyPLL_Init(MyPLL_t *pll);

/* 清 PLL 相位/频率/滤波器状态，不清系数；进入/退出速度界面时调用 */
void MyPLL_Clear(MyPLL_t *pll);

/* 用 EMF 粗估转速更新 f_coarse 和 EMF 高通/低通截止 */
void MyPLL_SetCoarseRpm(MyPLL_t *pll, int16_t rpm_out);

/* 用指定输出轴转速给 PLL 播种，1=播种成功 */
uint8_t MyPLL_SeedRpm(MyPLL_t *pll, int16_t rpm_out);

/* 每个 5kHz 瞬时 EMF 调用：EMF 高通/低通、正交混频、I/Q 两级低通 */
void MyPLL_Sample(MyPLL_t *pll, int16_t emf_mv);

/* 每 2ms 调用：未播种时按 EP_SEED_MIN_RPM 自动播种，然后更新 PLL 环路 */
void MyPLL_Update(MyPLL_t *pll);

/* 取当前有效 PLL 频率对应的输出轴转速幅值，rpm */
int16_t MyPLL_GetOutputRpm(const MyPLL_t *pll);

/* 取当前粗估转速（带方向），rpm；失锁时可能为 0 */
int16_t MyPLL_GetCoarseRpm(const MyPLL_t *pll);

/* 1=已播种且当前 I/Q 幅值有效（可把 PllSpd 当作可信反馈）；0=未锁定/幅值不足 */
uint8_t MyPLL_IsValid(const MyPLL_t *pll);

#endif
